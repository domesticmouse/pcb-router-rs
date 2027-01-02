# Research: KiCad 6–10 Differential Pair, Length, and Skew Rules (`.kicad_pro`, `.kicad_dru`, `kicad-cli` DRC)

**Ticket:** [#430](https://github.com/domesticmouse/pcb-router-rs/issues/430) (`wayfinder:research`)
**Map:** [#429](https://github.com/domesticmouse/pcb-router-rs/issues/429) (Map: Differential Pairs and Length/Skew Matching (#325))
**Blocks:** [#433](https://github.com/domesticmouse/pcb-router-rs/issues/433) (Domain model & KiCad rule import), [#434](https://github.com/domesticmouse/pcb-router-rs/issues/434) (DRC verification & `kicad-cli` parity)

**Primary sources audited:**
- **Upstream KiCad source (`KiCad/kicad-source-mirror`):**
  - Branches verified: `6.0` (`2bc8c0ace5`), `7.0` (`8ad2755ae3`), `8.0` (`d7388e2a70`), `9.0` (`ce707d0a6c`), `10.0` (`cf39ad901a`).
  - Diff-pair naming & pairing: `pcbnew/drc/drc_engine.cpp` (`DRC_ENGINE::MatchDpSuffix`, `DRC_ENGINE::IsNetADiffPair`), `pcbnew/board.cpp` (`BOARD::MatchDpSuffix`, `BOARD::DpCoupledNet`), `pcbnew/pcbexpr_functions.cpp` (`inDiffPairFunc`, `isCoupledDiffPairFunc`, `hasNetclassFunc`, `hasExactNetclassFunc`).
  - `.kicad_pro` schema & defaults: `pcbnew/board_design_settings.cpp`, `common/project/net_settings.cpp`, `common/netclass.cpp`, `pcbnew/drc/drc_item.cpp`.
  - `.kicad_dru` parser & docs: `pcbnew/drc/drc_rule_parser.cpp`, `pcbnew/drc/drc_rule.h`, `pcbnew/dialogs/panel_setup_rules_help_{1clauses,2constraints,6notes,8expression_functions}.md`.
  - DRC test providers & length calculation: `pcbnew/drc/drc_test_provider_diff_pair_coupling.cpp`, `pcbnew/drc/drc_test_provider_matched_length.cpp`, `pcbnew/length_delay_calculation/length_delay_calculation.cpp`.
- **Empirical verification:** Local `/opt/homebrew/bin/kicad-cli` **10.0.9** (`kicad-cli pcb drc --format json --severity-all`) run against synthetic `.kicad_pcb` + `.kicad_pro` + `.kicad_dru` test fixtures.
- **Local codebase audited (`origin/main @ 32fd3ce`):**
  - [`crates/pcb-io/src/kicad/rules.rs`](../../crates/pcb-io/src/kicad/rules.rs)
  - [`crates/pcb-io/src/kicad.rs`](../../crates/pcb-io/src/kicad.rs)
  - [`fixtures/kicad/micropetal_uno_r3.kicad_pro`](../../fixtures/kicad/micropetal_uno_r3.kicad_pro)

---

## Executive Summary

Auditing KiCad 6.0–10.0 C++ source code and empirically verifying against `kicad-cli` 10.0.9 yields **six high-impact findings** for [#433](https://github.com/domesticmouse/pcb-router-rs/issues/433) and [#434](https://github.com/domesticmouse/pcb-router-rs/issues/434):

1. **Diff-pair net naming uses a single reverse-scan algorithm (`MatchDpSuffix`), unchanged across KiCad 6.0–10.0, with several non-obvious rules:** it scans right-to-left skipping trailing digits (`0`–`9`) and `_`, then matches **case-sensitive** `+`/`-` or `P`/`N` only (no lowercase `p`/`n`, no delimiter required, empty base name `"P"`/`"N"` allowed, hierarchical sheet prefixes preserved verbatim, and both legs must exist on the board).
2. **`.kicad_pro` netclass `diff_pair_width` / `diff_pair_gap` / `diff_pair_via_gap` are routing targets (`Opt`), NOT hard DRC bounds — except when `diff_pair_gap < clearance`:** KiCad synthesizes an implicit `CLEARANCE_CONSTRAINT` rule (`A.hasExactNetclass(...) && AB.isCoupledDiffPair()`) lowering intra-pair clearance to `diff_pair_gap` so tight pairs do not trip standard clearance DRC. Neither `diff_pair_via_gap` nor `diff_pair_dimensions` generates DRC violations.
3. **`.kicad_dru` custom rules are required for DRC enforcement of `diff_pair_gap` (`min`/`max`), `diff_pair_uncoupled` (`max`), `length` (`min`/`max`), and `skew` (`min`/`max`):** All four constraints exist in KiCad 6–10; `(within_diff_pairs)` on `skew` was added in KiCad 9.0, and time-domain units (`ps`/`ns`) plus `tuning_profiles` were added in KiCad 10.0. There is no `(priority ...)` clause — **later rules in `.kicad_dru` override earlier ones**.
4. **Length measurement (`LENGTH_DELAY_CALCULATION`) sums centerline track/arc length + via signal-transition barrel height + pad `die_length`, with pad/via clipping:**
   - When `use_height_for_length_calcs` is `true` (KiCad default), via height is `StackupHeight(firstConnectedLayer, lastConnectedLayer)` (the **signal transition span**, not the drill span). Empirically, KiCad includes **full outer copper thickness** for `F.Cu`/`B.Cu` and **half inner copper thickness** for inner layers (e.g., `F.Cu → In1.Cu` = `0.035 + 0.20 + 0.035/2 = 0.2525 mm`; `F.Cu → B.Cu` = full board stackup thickness `1.5400 mm`).
   - Tracks terminating at a pad center are clipped by `OptimiseTraceInPad` to a straight chord from pad center to pad-outline exit (shortening detours and arcs inside pads); tracks stopping at a pad edge (not center) are NOT extended.
5. **Diff-pair coupling DRC (`DRC_TEST_PROVIDER_DIFF_PAIR_COUPLING`) measures edge-to-edge gap of parallel projections with `DRCEpsilon` (`0.0005 mm`) tolerance and excludes `tuning_pattern` items:** `computedGap = dist - (wP + wN)/2`; `totalUncoupled = max(totalLengthP, totalLengthN) - totalCoupled`. KiCad 10.0 also has an observable map-key quirk in `DIFF_PAIR_KEY` that causes `diff_pair_gap_out_of_range` to still fire (and fire twice when uncoupled fails) even when both `diff_pair_gap` and `diff_pair_uncoupled` are specified in one rule.
6. **Current `pcb-io` gap:** [`crates/pcb-io/src/kicad/rules.rs`](../../crates/pcb-io/src/kicad/rules.rs) currently ignores `diff_pair_width`, `diff_pair_gap`, `diff_pair_via_gap`, `diff_pair_dimensions`, `tuning_pattern_settings`, `use_height_for_length_calcs`, and `rule_severities`, and [`crates/pcb-io/src/kicad.rs`](../../crates/pcb-io/src/kicad.rs#L349-L353) warns without parsing sibling `.kicad_dru` files.

---

## 1. Differential Pair Net Naming & Pairing (KiCad 6–10)

### 1.1 Exact Algorithm (`MatchDpSuffix`)

Both `DRC_ENGINE::MatchDpSuffix` (`pcbnew/drc/drc_engine.cpp:2446-2493` on `10.0`; identical on `6.0:1260`, `7.0:1719`, `8.0:1780`, `9.0:1884`) and `BOARD::MatchDpSuffix` (`pcbnew/board.cpp:2730-2774` on `10.0`) implement the exact same right-to-left scan:

```cpp
int DRC_ENGINE::MatchDpSuffix( const wxString& aNetName, wxString& aComplementNet,
                               wxString& aBaseDpName )
{
    int rv = 0;
    int count = 0;

    for( auto it = aNetName.rbegin(); it != aNetName.rend() && rv == 0; ++it, ++count )
    {
        int ch = *it;

        if( ( ch >= '0' && ch <= '9' ) || ch == '_' )
            continue;
        else if( ch == '+' ) { aComplementNet = wxT( "-" ); rv =  1; }
        else if( ch == '-' ) { aComplementNet = wxT( "+" ); rv = -1; }
        else if( ch == 'N' ) { aComplementNet = wxT( "P" ); rv = -1; }
        else if( ch == 'P' ) { aComplementNet = wxT( "N" ); rv =  1; }
        else break;
    }

    if( rv != 0 && count >= 1 )
    {
        aBaseDpName    = aNetName.Left( aNetName.Length() - count );
        aComplementNet = aBaseDpName + aComplementNet + aNetName.Right( count - 1 );
    }

    return rv;
}
```

A net is recognized as a differential pair by `DRC_ENGINE::IsNetADiffPair` (`drc_engine.cpp:2496-2523`) and `BOARD::DpCoupledNet` (`board.cpp:2777-2789`) **if and only if**:
1. `MatchDpSuffix` returns `polarity != 0` (`+1` for `+`/`P`, `-1` for `-`/`N`), **and**
2. `board->FindNet( coupledNetName ) != nullptr` (exact full-net-name match on the board).

### 1.2 Exact Edge-Case Matrix (Source-Verified + Empirically Verified on `kicad-cli` 10.0.9)

| Net Pair / Case | Paired? | Polarity (`+` / `-`) | `baseName` | `inDiffPair(...)` Behavior | Notes |
|---|---|---|---|---|---|
| `USB_P` / `USB_N` | **Yes** | `USB_P` (+), `USB_N` (−) | `"USB_"` | Matches `'USB_'` **and** `'USB'` | `inDiffPairFunc` (`pcbexpr_functions.cpp:1390`) strips one trailing `_` on fallback |
| `SIG+` / `SIG-` | **Yes** | `SIG+` (+), `SIG-` (−) | `"SIG"` | Matches `'SIG'` | Standard `+`/`-` convention |
| `/USB_D+` / `/USB_D-` | **Yes** | `/USB_D+` (+), `/USB_D-` (−) | `"/USB_D"` | Matches `'/USB_D'`, `'/USB*'` | Full hierarchical net name is preserved verbatim |
| `/S1/CLK_P` / `/S2/CLK_N` | **No** | — | — | `false` | Complement of `/S1/CLK_P` is `/S1/CLK_N` (missing); sheet prefixes must match |
| `lower_p` / `lower_n` | **No** | — | — | `false` | **Case-sensitive**: only uppercase `'P'`/`'N'` and `'+'`/`'-'` match |
| `LVDS_P0` / `LVDS_N0` | **Yes** | `LVDS_P0` (+), `LVDS_N0` (−) | `"LVDS_"` | Matches `'LVDS'` and `'LVDS_'` | Trailing digits/`_` are skipped; note trailing `"0"` is excluded from `baseName` |
| `DP` / `DN` | **Yes** | `DP` (+), `DN` (−) | `"D"` | Matches `'D'` | No `_` delimiter required before `P`/`N` |
| `P` / `N` | **Yes** | `P` (+), `N` (−) | `""` | Matches `'*'` | Empty stem is accepted (`count = 1`) |
| `MIX+` / `MIX_N` | **No** | — | — | `false` | Mixed conventions never pair (`MIX-` and `MIX_P` do not exist) |
| `SOLO_P` | **No** | — | — | `false` | Unmatched net (`FindNet("SOLO_N") == nullptr`) |

---

## 2. `.kicad_pro` Schema for Differential Pairs, Length, and Skew

All dimensional values in `.kicad_pro` PCB sections are **floating-point millimeters (`mm`)** (converted via `pcbIUScale.mmToIU` / `IUTomm`, where `1 IU = 1 nm`), except schematic wire/bus widths (mils) and integer enums/percentages.

### 2.1 `net_settings.classes[]` (`common/project/net_settings.cpp:71-167`, `common/netclass.cpp:39-86`)

| JSON Key | Type & Units | `Default` Netclass Default | Named Netclass Default | Role in KiCad (`drc_engine.cpp:313-364`) |
|---|---|---|---|---|
| `diff_pair_width` | `f64` (mm) | `0.2` | `None` (inherits `Default`) | **Routing target (`Opt`) only** on `TRACK_WIDTH_CONSTRAINT` (condition: `A.hasExactNetclass(nc) && A.inDiffPair('*')`); `Min` remains `rules.min_track_width`. |
| `diff_pair_gap` | `f64` (mm) | `0.25` | `None` (inherits `Default`) | **Routing target (`Opt`)** on `DIFF_PAIR_GAP_CONSTRAINT` (`Min = rules.min_clearance`, no `Max`). **Special clearance override:** if `diff_pair_gap < nc.clearance`, KiCad synthesizes an implicit `CLEARANCE_CONSTRAINT` (`Min = diff_pair_gap`) for `A.hasExactNetclass(nc) && AB.isCoupledDiffPair()`, allowing coupled legs to route closer than general clearance. Empirically verified in Exp 5. |
| `diff_pair_via_gap` | `f64` (mm) | `0.25` | `None` (inherits `Default`) | **Interactive router only** (via pair spacing during differential pair routing); creates **no** DRC rule. |
| `tuning_profile` | `String` | `""` | `""` | **KiCad 10.0 only** (`net_settings.meta.version == 5`, `migrateSchema4to5`). Links netclass to `tuning_profiles.tuning_profiles_impedance_geometric[]` for per-layer implicit `TRACK_WIDTH_CONSTRAINT` / `DIFF_PAIR_GAP_CONSTRAINT` (exact `min == opt == max`, controlled by `rule_severities.tuning_profile_track_geometries`) and time-domain propagation delay calculations. |

*(Composite netclass resolution in KiCad 8–10 resolves `diff_pair_width`, `diff_pair_gap`, and `diff_pair_via_gap` by ascending `priority` with `Default` fallback per unset field, identical to `track_width`/`clearance`/`via_diameter`/`via_drill` in [`crates/pcb-io/src/kicad/rules.rs`](../../crates/pcb-io/src/kicad/rules.rs#L784-L800).)*

### 2.2 `board.design_settings.diff_pair_dimensions` (`pcbnew/board_design_settings.cpp:479-523`)

Array of UI preset objects for quick switching in the interactive router (not used by DRC). Entries missing any of the three keys are skipped on load:

```json
"diff_pair_dimensions": [
  { "width": 0.2, "gap": 0.25, "via_gap": 0.25 }
]
```

| Field | Type & Units | Notes |
|---|---|---|
| `width` | `f64` (mm) | Preset differential pair track width |
| `gap` | `f64` (mm) | Preset edge-to-edge gap between tracks |
| `via_gap` | `f64` (mm) | Preset gap between differential pair vias |

### 2.3 `board.design_settings.tuning_pattern_settings` (`pcbnew/board_design_settings.cpp:249-251, 670-736`)

Contains three identically-structured meander generator default objects (`single_track_defaults`, `diff_pair_defaults`, `diff_pair_skew_defaults`), matching [`fixtures/kicad/micropetal_uno_r3.kicad_pro`](../../fixtures/kicad/micropetal_uno_r3.kicad_pro#L191-L216):

| Field | Type & Units | Default (Single / Skew / Diff Pair) | Semantics |
|---|---|---|---|
| `min_amplitude` | `f64` (mm) | `0.2` / `0.2` / `0.2` | Minimum meander wave amplitude |
| `max_amplitude` | `f64` (mm) | `1.0` / `1.0` / `1.0` | Maximum meander wave amplitude |
| `spacing` | `f64` (mm) | `0.6` / `0.6` / `1.0` | Center-to-center pitch between adjacent meander loops |
| `corner_style` | `i32` enum | `1` (round) | `0` = `PNS::MEANDER_STYLE_CHAMFER` (45° mitered); non-zero (`1`) = `PNS::MEANDER_STYLE_ROUND` (arc-rounded) |
| `corner_radius_percentage` | `i32` (0–100) | `80` | Corner rounding radius percentage |
| `single_sided` | `bool` | `false` | `false` = alternating symmetric meanders; `true` = one-sided meanders |

### 2.4 `board.design_settings.rules.use_height_for_length_calcs` (`pcbnew/board_design_settings.cpp:266-267`)

- **Type:** `bool`
- **Default:** `true` (confirmed in `board_design_settings.cpp:267` and [`fixtures/kicad/micropetal_uno_r3.kicad_pro`](../../fixtures/kicad/micropetal_uno_r3.kicad_pro#L144)).
- **Effect:** Controls whether `LENGTH_DELAY_CALCULATION::StackupHeight` adds vertical via barrel height to net length and skew calculations (see §4.1).

### 2.5 `board.design_settings.rule_severities` (`pcbnew/drc/drc_item.cpp:264-283`)

Valid JSON values: `"error"`, `"warning"`, `"ignore"` (also `"exclusion"` in `.kicad_dru` `(severity ...)`). Default for all four keys is `"error"`:

| `.kicad_pro` Key / JSON `type` | Internal Enum (`drc_item.cpp`) | Default Severity | Human Description |
|---|---|---|---|
| `diff_pair_gap_out_of_range` | `DRCE_DIFF_PAIR_GAP_OUT_OF_RANGE` | `"error"` | `"Differential pair gap out of range"` |
| `diff_pair_uncoupled_length_too_long` | `DRCE_DIFF_PAIR_UNCOUPLED_LENGTH_TOO_LONG` | `"error"` | `"Differential uncoupled length too long"` |
| `length_out_of_range` | `DRCE_LENGTH_OUT_OF_RANGE` | `"error"` | `"Track length out of range"` |
| `skew_out_of_range` | `DRCE_SKEW_OUT_OF_RANGE` | `"error"` | `"Skew between tracks out of range"` |

*(Also relevant in KiCad 10.0: `tuning_profile_track_geometries`, default `"ignore"`, and `missing_tuning_profile`, default `"warning"`.)*

---

## 3. `.kicad_dru` Custom Rule Grammar & Condition Predicates

Source: `pcbnew/drc/drc_rule_parser.cpp:170-926`, `pcbnew/dialogs/panel_setup_rules_help_{1clauses,2constraints,6notes,8expression_functions}.md`.

### 3.1 S-Expression Grammar

```lisp
(version 1)                                   ; Required first top-level clause (DRC_RULE_FILE_VERSION = 1)

(rule <rule_name>                             ; Quoted string or symbol
  [(layer <layer_spec>)]                      ; Optional; at most one per rule:
                                              ;   outer | inner | "<layer_glob>" (e.g. "F.Cu", "In*.Cu")
  [(severity ignore|warning|error|exclusion)] ; Optional; overrides board rule_severities
  [(condition "<expression>")]                ; Optional; boolean expression over A (and B for 2-item rules)
  (constraint <type> <args>...)               ; One or more constraints; at most one of each <type> per rule
)
```

**Key grammar & precedence rules:**
- **No `(priority ...)` clause:** `parseDRC_RULE()` (`drc_rule_parser.cpp:327-375`) accepts **only** `constraint`, `condition`, `layer`, and `severity`. **Later rules in `.kicad_dru` take precedence over earlier rules**; custom `.kicad_dru` rules take precedence over implicit netclass/board-setup rules (`panel_setup_rules_help_6notes.md:7-9`).
- **One constraint per type per rule:** Duplicate constraint types inside a single `(rule ...)` are a parse error (`drc_rule_parser.cpp:572-576`).
- **Layer matching:** `parseLayer()` (`drc_rule_parser.cpp:846-895`) supports `outer` (`F.Cu` + `B.Cu`), `inner` (all `In*.Cu`), or any canonical layer name with `*`/`?` wildcards (`wxString::Matches`).

### 3.2 Constraint Forms for Differential Pairs, Length, and Skew

| Constraint | Arguments (`drc_rule_parser.cpp:553-557, 707-797`) | Units Allowed | KiCad Version |
|---|---|---|---|
| `diff_pair_gap` | `(min <val>)` `(opt <val>)` `(max <val>)` (any subset) | Distance (`mm`, `mil`, `in`, `um`) | 6.0–10.0 |
| `diff_pair_uncoupled` | `(max <val>)` (parser also accepts `min`/`opt`, DRC checks `Max` only) | Distance | 6.0–10.0 |
| `length` | `(min <val>)` `(opt <val>)` `(max <val>)` (any subset) | Distance (6–10); Time `ps`/`ns` (**10.0+**, no mixing distance & time) | 6.0–10.0 |
| `skew` | `(min <val>)` `(opt <val>)` `(max <val>)` `[(within_diff_pairs)]` | Distance (6–10); Time `ps`/`ns` (**10.0+**) | 6.0–10.0 (`within_diff_pairs` added in **9.0**) |

**Canonical examples:**
```lisp
(version 1)

(rule "USB_DP_Coupling"
  (layer "F.Cu")
  (condition "A.inDiffPair('/USB_D')")
  (constraint diff_pair_gap (min 0.15mm) (opt 0.20mm) (max 0.25mm))
  (constraint diff_pair_uncoupled (max 2.0mm))
)

(rule "USB_Intra_Skew"
  (condition "A.inDiffPair('/USB*')")
  (constraint skew (max 0.1mm) (within_diff_pairs))
  (constraint length (min 20mm) (opt 25mm) (max 30mm))
)

(rule "DDR_Byte_Lane_Skew"
  (condition "A.NetClass == 'DDR_DQ' || A.hasNetclass('DDR_DQS')")
  (constraint skew (max 0.5mm))
)
```

### 3.3 Condition Predicates & Wildcards (`pcbnew/pcbexpr_functions.cpp`)

All string-matching functions use `wxString::Matches()` (**case-sensitive** globbing: `*` matches 0+ characters, `?` matches 1 character). Operators: `==`, `!=`, `<`, `<=`, `>`, `>=`, `&&`, `||`, `!`, parentheses, single-quoted strings `'...'`.

| Predicate / Property | Semantics | Notes |
|---|---|---|
| `A.inDiffPair('<pattern>')` | `true` iff `A` is a connected item on a net with a valid complement net on the board, and `baseName` (or `baseName` with one trailing `_` stripped) matches `<pattern>`. | Empty pattern is a parse error (`pcbexpr_functions.cpp:1359`). `A.inDiffPair('*')` matches all diff pairs. |
| `AB.isCoupledDiffPair()` | `true` iff `A` and `B` belong to the same diff pair (for unary `diff_pair_gap`/`length`/`skew` checks where `B == nullptr`, returns `true` iff `A`'s complement net exists on the board; `pcbexpr_functions.cpp:1325-1336`). | Used by KiCad's implicit clearance override when `diff_pair_gap < clearance`. |
| `A.NetClass == '<name>'` | Compares `A`'s effective netclass name string. | For composite netclasses in KiCad 8–10 (e.g. `"USB,HighSpeed"`), exact string `==` only matches the composite string; prefer `A.hasNetclass('<name>')` for membership. |
| `A.hasNetclass('<pattern>')` | `true` if any constituent netclass of `A` matches `<pattern>` (`ContainsNetclassWithName`, `pcbexpr_functions.cpp:1486`). | Preferred in KiCad 8–10 for multi-netclass nets. |
| `A.NetName == '<name>'` | Compares `A`'s full hierarchical net name (e.g. `'/USB_D+'`). | Supports wildcards via `A.NetName == '/USB*'` in KiCad's `LIBEVAL` string `==`? No — `==` is exact string equality; use `A.inDiffPair(...)` or `A.NetClass` / `A.hasNetclass(...)` for glob patterns. |
| `A.fromTo('<pad1>', '<pad2>')` | `true` if `A` lies on the copper path between two named pads (e.g. `'U1-Pad1'`, `'J1-Pad2'`). | Scopes `length`/`skew` rules to a point-to-point sub-path on a multi-pin net. |

---

## 4. Empirical `kicad-cli` 10.0.9 DRC Verification & Measurement Semantics

All measurements below were verified by running `/opt/homebrew/bin/kicad-cli pcb drc --format json --severity-all` (KiCad **10.0.9**) against synthetic `.kicad_pcb` + `.kicad_pro` + `.kicad_dru` test fixtures.

### 4.1 Trace Length Measurement (`LENGTH_DELAY_CALCULATION`)

`DRC_TEST_PROVIDER_MATCHED_LENGTH` (`drc_test_provider_matched_length.cpp:348-429`) gathers all matched `PCB_TRACE_T`, `PCB_ARC_T`, `PCB_VIA_T`, and `PCB_PAD_T` items per `(rule, net)` and calls `CalculateLengthDetails` with `OptimiseVias = true, MergeTracks = true, OptimiseTracesInPads = true, InferViaInPad = false`:

$$\text{total} = \text{TrackLength} + \text{ViaLength} + \text{PadToDieLength}$$

| Geometry Case | Formula / Source (`length_delay_calculation.cpp`) | Empirical `kicad-cli` 10.0.9 Result |
|---|---|---|
| **Straight track, pad center to pad center** | Euclidean centerline distance (`10.0 mm`) | `10.0000 mm` |
| **Detour inside SMD pad** (`(10,16)→(10.8,16.8)→(20,16)` in 2×2 mm pad) | `OptimiseTraceInPad` (`lines 78-150, 720-736`) triggers when an endpoint **equals** `pad->GetPosition()`, replacing vertices inside the pad with a straight segment from pad center to pad-outline exit | `10.3038 mm` (raw polyline was `10.3661 mm`) |
| **Track stopping at pad edge** (`(10.5,22)→(20,22)`, not pad center) | `OptimiseTraceInPad` checks `CPoint(0) != pad->GetPosition()` → **no clipping and no extension to pad center** | `9.5000 mm` (exact centerline) |
| **90° Arc (`R = 5 mm`)** terminating at 2×2 mm pad centers | `PCB_ARC_T` is converted to `SHAPE_LINE_CHAIN(SHAPE_ARC)` (`lines 865-878`). Raw arc length = $\frac{\pi}{2}\cdot 5 = 7.8540\text{ mm}$; `clipLineToPad` replaces the arc portions inside both pads with straight chords to pad centers | `7.8512 mm` (item reports `7.8540 mm`; pad clipping shortens by `0.0028 mm`) |
| **Via barrel height (`use_height_for_length_calcs = false`)** | `StackupHeight` returns `0` (`lines 330, 473-474`) | `10.0000 mm` (`+0.0000 mm`) |
| **Via barrel height, 2L explicit stackup** (`F.Cu 0.035 + core 1.51 + B.Cu 0.035 = 1.58 mm`, `use_height = true`) | `StackupHeight(F.Cu, B.Cu)` = full outer-to-outer stackup thickness (`0.035 + 1.51 + 0.035`) | `11.5800 mm` (`+1.5800 mm`) |
| **Via barrel height, 2L no stackup** (`(general (thickness 1.6))`, `use_height = true`) | `BuildDefaultStackupList` uses board thickness `1.6 mm` (`lines 483-485`) | `11.6000 mm` (`+1.6000 mm`) |
| **Via barrel height, 4L explicit stackup** (`F.Cu 0.035, prepreg 0.20, In1.Cu 0.035, core 1.00, In2.Cu 0.035, prepreg 0.20, B.Cu 0.035`, total `1.54 mm`) | `optimiseVias` (`lines 618-717`) computes the **signal transition span** (`cuStack.front()` to `cuStack.back()`), NOT the physical drill span. Outer layers contribute full copper thickness; inner layers contribute **half** copper thickness: `F.Cu → In1.Cu` = `0.035 + 0.20 + 0.035/2 = 0.2525 mm`; `F.Cu → B.Cu` = `1.5400 mm` | `F.Cu → In1.Cu`: `10.2525 mm` (`+0.2525 mm`); `F.Cu → B.Cu`: `11.5400 mm` (`+1.5400 mm`) |
| **Pad `die_length`** (`1.25 mm` + `0.75 mm` on 10 mm track) | Sums `pad->GetPadToDieLength()` (`lines 344-345`) | `12.0000 mm` (`+2.0000 mm`) |

*(Note: `OptimiseTraceInVia` (`lines 240-256, 739-838`) similarly clips trace detours inside a via's annular pad to a straight segment from via center to via-pad boundary.)*

### 4.2 Differential Pair Coupling, Gap Tolerance, and Uncoupled Length

Source: `pcbnew/drc/drc_test_provider_diff_pair_coupling.cpp:66-769`.

1. **Exclusions:** Items belonging to a `tuning_pattern` generator group (`isInTuningPattern`) are excluded from both coupled segments and `totalLengthP`/`totalLengthN`.
2. **Parallel projection & line-of-sight:**
   - Straight segments on the same copper layer (non-intersecting, squared length > 2 nm²) are projected onto each other (`commonParallelProjection`, `lines 66-105`).
   - Concentric arcs on the same copper layer (center distance `< width`, radius diff ratio `<= 0.5`, overlap angle `> m_MinParallelAngle`) are projected angularly (`lines 108-205, 416-435`).
   - A line-of-sight check (`tree->CheckColliding`, `lines 383-390, 478-485`) rejects any pair with another copper item between them.
3. **Edge-to-edge gap & `DRCEpsilon` (`0.0005 mm = 500 nm`):**
   - `computedGap = sqrt(sqDist(coupledP, coupledN)) - (widthP + widthN) / 2` (`lines 330-333`).
   - Initial coupling check allows `DRCEpsilon`: fails min iff `computedGap < Min - 500 nm`, fails max iff `computedGap > Max + 500 nm` (`lines 635-647`).
   - Empirically verified on `diff_pair_gap (min 0.2mm) (max 0.3mm)`: gap `0.1996 mm` **passes**, gap `0.1994 mm` **fails**, gap `0.3100 mm` **fails**.
4. **Uncoupled length formula:**
   - `totalCoupled` sums the length of `coupledN` across all coupled sub-segments whose gap is within `[Min - eps, Max + eps]` (`lines 650-651`).
   - `totalUncoupled = max(totalLengthP, totalLengthN) - totalCoupled` (`lines 654-660`).
   - Violates `diff_pair_uncoupled_length_too_long` iff `totalUncoupled > val.Max()` (no epsilon; `line 667`).
5. **KiCad 10.0 `DIFF_PAIR_KEY` quirk (empirically observed):** Because `evaluateDpConstraints` (`lines 511-548`) inserts into `dpRuleMatches[key]` *inside* the loop over `{DIFF_PAIR_GAP_CONSTRAINT, MAX_UNCOUPLED_CONSTRAINT}`, a rule with both constraints creates two map entries: one with only `gapConstraint` (which always emits `diff_pair_gap_out_of_range` for any parallel out-of-range segment, even when `totalUncoupled <= max`), and a second with both constraints (which emits `diff_pair_uncoupled_length_too_long` plus a duplicate `diff_pair_gap_out_of_range` when `totalUncoupled > max`). Our own `pcb-drc` should model the clean intended semantics (`uncoupled <= max` suppresses gap violations on uncoupled breakout regions, or document parity carefully in [#434](https://github.com/domesticmouse/pcb-router-rs/issues/434)).

### 4.3 Skew Calculation (Net-Group vs. Intra-Pair)

Source: `pcbnew/drc/drc_test_provider_matched_length.cpp:147-276`.

- Reference length is `maxLength = max(ent.total)` over the comparison group (`lines 163-171`).
- For every net in the group, `skew = KiROUND(ent.total - maxLength)` (always `<= 0`).
- Violates `skew_out_of_range` if `abs(skew) > Max`, or (for non-reference nets) `abs(skew) < Min` (`lines 194-198`).
- **Without `(within_diff_pairs)`:** All nets matched by the rule form one group (e.g., 4 nets across 2 diff pairs are all compared against the single longest net).
- **With `(within_diff_pairs)` (KiCad 9+):** Matched nets are partitioned into pairs via `m_board->DpCoupledNet(connection.netinfo)` and `checkSkewsImpl` is run independently per pair (empirically verified in Exp 4A vs. 4B).

### 4.4 Exact `kicad-cli pcb drc --format json` Violation Schemas

Every violation in `report.violations[]` has the top-level fields `type`, `severity`, `description`, and `items[]` (each item has `description`, `pos: {x, y}`, `uuid`):

```json
{
  "type": "length_out_of_range",
  "severity": "error",
  "description": "Track length out of range (rule 'all_len' min length 100.0000 mm; actual 7.8512 mm)",
  "items": [
    { "description": "Track (arc) [ARC_NET] on F.Cu, length 7.8540 mm", "pos": { "x": 10.0, "y": 33.0 }, "uuid": "..." },
    { "description": "Pad 7 [ARC_NET] of  on F.Cu", "pos": { "x": 10.0, "y": 28.0 }, "uuid": "..." }
  ]
}
```

```json
{
  "type": "skew_out_of_range",
  "severity": "error",
  "description": "Skew between tracks out of range (rule 'intra_skew' max skew 0.3000 mm; actual -0.5000 mm; target net length 10.5000 mm (from PAIR1_N); actual 10.0000 mm)",
  "items": [
    { "description": "Track [PAIR1_P] on F.Cu, length 10.0000 mm", "pos": { "x": 10.0, "y": 10.0 }, "uuid": "..." }
  ]
}
```

```json
{
  "type": "diff_pair_gap_out_of_range",
  "severity": "error",
  "description": "Differential pair gap out of range (dp_both_fail maximum gap 0.3000 mm; actual 0.6000 mm)",
  "items": [
    { "description": "Track [DP1_P] on F.Cu, length 2.0000 mm", "pos": { "x": 20.0, "y": 10.0 }, "uuid": "..." },
    { "description": "Track [DP1_N] on F.Cu, length 1.5000 mm", "pos": { "x": 20.5, "y": 10.8 }, "uuid": "..." }
  ]
}
```

```json
{
  "type": "diff_pair_uncoupled_length_too_long",
  "severity": "error",
  "description": "Differential uncoupled length too long (dp_both_fail maximum uncoupled length 1.0000 mm; actual 2.1103 mm)",
  "items": [
    { "description": "Track [DP1_P] on F.Cu, length 10.0000 mm", "pos": { "x": 10.0, "y": 10.0 }, "uuid": "..." },
    { "description": "Track [DP1_N] on F.Cu, length 10.0000 mm", "pos": { "x": 10.0, "y": 10.45 }, "uuid": "..." }
  ]
}
```

*(Note: `DRC_ITEM::GetAuxItem2ID()` / `GetAuxItem3ID()` in `drc_item.cpp:495-512` caps `diff_pair_uncoupled_length_too_long` JSON `items` to the first P item and first N item even though all items are added internally.)*

---

## 5. Recommendations for Downstream Decisions (#433, #434)

1. **For [#433](https://github.com/domesticmouse/pcb-router-rs/issues/433) (Domain Model & `pcb-io` Import):**
   - Implement KiCad's exact `MatchDpSuffix` reverse-scan algorithm for automatic diff-pair discovery from net names, preserving hierarchical prefixes and case sensitivity.
   - Extend [`crates/pcb-io/src/kicad/rules.rs`](../../crates/pcb-io/src/kicad/rules.rs) to parse `diff_pair_width`, `diff_pair_gap`, `diff_pair_via_gap` on netclasses (with composite priority resolution), `use_height_for_length_calcs` (default `true`), `tuning_pattern_settings`, and the four `rule_severities` keys.
   - Add a focused `.kicad_dru` parser in `pcb-io` supporting `(version 1)`, `(rule ...)`, `(layer ...)`, `(severity ...)`, `(condition ...)` (`A.inDiffPair`, `AB.isCoupledDiffPair`, `A.NetClass`, `A.hasNetclass`, `A.NetName`, `&&`/`||`/`!`), and `(constraint diff_pair_gap|diff_pair_uncoupled|length|skew ...)` with later-rule-wins precedence and `(within_diff_pairs)`.
2. **For [#434](https://github.com/domesticmouse/pcb-router-rs/issues/434) (`pcb-drc` Verification & `kicad-cli` Parity):**
   - Implement the implicit intra-pair clearance override (`diff_pair_gap < clearance` relaxes `A`/`B` clearance for coupled diff-pair legs only).
   - Match `LENGTH_DELAY_CALCULATION` semantics: straight + exact arc centerlines, pad `die_length`, and `use_height_for_length_calcs` via signal-transition `StackupHeight` (full outer copper, half inner copper).
   - Match `DRC_TEST_PROVIDER_DIFF_PAIR_COUPLING` edge-to-edge gap calculation with `500 nm` (`DRCEpsilon`) tolerance and `max(lenP, lenN) - coupled` uncoupled length.
   - Support both net-group skew and `(within_diff_pairs)` intra-pair skew, and cross-check all four violation types against `kicad-cli pcb drc --format json` in `pcb-harness`.
