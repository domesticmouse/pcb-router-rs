# Research Audit: KiCad Fixtures and Cross-Crate Handling for Unflashed THT Pads, Width Floors, and Arc Tessellation

- **Repository:** `domesticmouse/pcb-router-rs`
- **Scope:** Empirical inventory across all 10 `fixtures/kicad/` boards (`.kicad_pcb`, `.kicad_pro`, `manifest.json`), full cross-crate primary-source code audit, and official KiCad documentation verification.
- **Methodology:** Reproducible S-expression parser + 60-digit `Decimal` verification script across all fixture `.kicad_pcb`, `.kicad_pro`, and `manifest.json` files.

---

## Executive Summary

1. **Unflashed / partial-layer Through-Hole Pads (THT):** Across all 10 `fixtures/kicad/` boards, **0 of 1,063** plated **Through-Hole Pads (THT)** are unflashed or partial-layer — 100% declare `(layers "*.Cu" ...)` (all 1,061 KiCad 10 THT pads also carry `(remove_unused_layers no)`), and all 25 **Non-Plated Through-Hole (NPTH)** pads map to `LayerSet::All`. Consequently, hardening cross-crate unflashed THT barrel handling will cause **0 new DRC errors and 0 connectivity changes** on all 10 existing fixtures. However, the cross-crate audit reveals major gaps on synthetic/future partial-layer boards: `pcb-pour/src/filler.rs` and `pcb-pour/src/legality.rs` enforce unflashed barrel clearances and **Anti-Pads**, whereas `pcb-drc` (`checks.rs`, `zones.rs`), `pcb-router-grid` (`obstacles.rs`, `grid.rs`, `astar.rs`), and `pcb-router-shape` (`narrowphase.rs`, `spatial.rs`) all omit unflashed barrel copper clearance for tracks, **Filled Copper Zones**, and disjoint-layer **Blind/Buried Vias** — including `crates/pcb-drc/tests/drc_and_oracle.rs:582`, where a foreign track on unflashed `LayerId(1)` passes straight through the center of `F_THT`'s `0.8 mm` barrel with zero reported errors.
2. **`Board::validate()` Routing Target vs. DRC Floor (`net.trace_width < rules.min_trace_width`):** **0** `fixtures/kicad/` boards, **0** `.kicad_pro` netclasses, **0** `manifest.json` overrides, and **0** workspace unit/integration tests currently construct `net.trace_width < rules.min_trace_width` with `net.min_trace_width == None`. `pcb-io/src/kicad/rules.rs` already clamps all `.kicad_pro` and `DesignRulesOverride` paths to guarantee `effective_min_trace_width(net) <= effective_trace_width(net)`, while `Board::validate()` (`crates/pcb-core/src/board.rs:1160-1180`) leaves a validation hole for programmatically constructed `Board`s where a net's **Routing Target** falls below the inherited board **DRC Floor**.
3. **Arc tessellation precision and vertex impact (`tessellate_arc_mm` & `Edge.Cuts` circles):** Across all 10 fixtures, `pcb-io` parses **7,828 arcs** (`7,827` copper `(arc ...)` tracks with `r ∈ [0.1536, 1.0000] mm`, plus `1` `Edge.Cuts` `(gr_arc ...)` in `sample_breakout` at `r = 2.000046 mm`) and **1** `Edge.Cuts` `(gr_circle ...)` (`sample_breakout`, `r = 1.0 mm`, `71` steps — 1 step below the `72` cap). Today **0** fixture arcs hit the `64` cap (max raw steps = `25`) and **0** circles hit the `72` cap; switching to a numerically stable centered-frame calculation at `0.001 mm` tolerance yields **0 vertex delta on every fixture** (`72,747` arc vertices + `71` circle vertices = `72,818` total) under uncapped, `256`, `512`, and `1024` caps, while reducing worst-case fixture vertex radial cancellation error from **`2.295e-10 mm`** to **`3.12e-14 mm`** (~7,350×) and eliminating up to **`0.0476–0.0599 mm`** sagitta error on large-radius (`r = 50 mm`) arcs/circles outside the current fixture set.

---

## 1. Unflashed / Partial-Layer Through-Hole Pads (THT) Across Fixtures and Crates

### 1.1 Empirical Inventory Across All `fixtures/kicad/` Boards

Every `.kicad_pcb` file in `fixtures/kicad/` (plus `fixtures/kicad/manifest.json`) was parsed and audited against `crates/pcb-io/src/kicad/elements.rs:417-451` (`parse_layer_names_to_set`) and `L520-668` (`parse_raw_pad`).

| Fixture | Copper Layers (Role) | Total THT (`thru_hole`) | Partial-Layer / Unflashed THT | Raw Copper Layer Tokens on THT | `(remove_unused_layers no)` | NPTH | SMD |
| :--- | :--- | ---: | ---: | :--- | ---: | ---: | ---: |
| `combined_unit` | 4 (`F.Cu`: sig, `In1.Cu`: pwr, `In2.Cu`: sig, `B.Cu`: sig) | 368 | **0** | `*.Cu` (368) | 368 | 2 | 1,029 |
| `drum_sequencer` | 2 (`F.Cu`: sig, `B.Cu`: sig) | 166 | **0** | `*.Cu` (166) | 166 | 4 | 620 |
| `drum_sequencer_riser` | 2 (`F.Cu`: sig, `B.Cu`: sig) | 30 | **0** | `*.Cu` (30) | 30 | 19 | 0 |
| `envelope_follower` | 2 (`F.Cu`: sig, `B.Cu`: sig) | 74 | **0** | `*.Cu` (74) | 74 | 0 | 128 |
| `fm_drum` | 2 (`F.Cu`: sig, `B.Cu`: sig) | 88 | **0** | `*.Cu` (88) | 88 | 0 | 298 |
| `hi_hat` | 2 (`F.Cu`: sig, `B.Cu`: sig) | 67 | **0** | `*.Cu` (67) | 67 | 0 | 234 |
| `kick_drum` | 2 (`F.Cu`: sig, `B.Cu`: sig) | 83 | **0** | `*.Cu` (83) | 83 | 0 | 160 |
| `output_mixer_2` | 2 (`F.Cu`: sig, `B.Cu`: sig) | 110 | **0** | `*.Cu` (110) | 110 | 0 | 142 |
| `sample_breakout` | 2 (`F.Cu`: sig, `B.Cu`: sig) | 2 | **0** | `*.Cu` (2) | 0 (KiCad 8 omitted) | 0 | 4 |
| `snare_drum` | 2 (`F.Cu`: sig, `B.Cu`: sig) | 75 | **0** | `*.Cu` (75) | 75 | 0 | 213 |
| **Total (10 fixtures)** | — | **1,063** | **0** | **`*.Cu` (1,063 / 100%)** | **1,061** | **25** | **2,828** |

**Key fixture findings:**
- **Zero partial-layer THT pads exist in `fixtures/kicad/`:** `combined_unit.kicad_pcb` (the sole 4-layer fixture) has 368 plated **Through-Hole Pads (THT)**, and all 368 use `(layers "*.Cu" ...)` with `(remove_unused_layers no)` and `0` `(padstack ...)` overrides. Zero pads anywhere in `fixtures/kicad/` use `F&B.Cu`, explicit subsets of copper layers, or `(remove_unused_layers yes)`.
- **NPTH handling:** All 25 **Non-Plated Through-Hole (NPTH)** pads (`2` in `combined_unit`, `4` in `drum_sequencer`, `19` in `drum_sequencer_riser`) are unconditionally mapped to `layers: LayerSet::All` with `shape: Circle { diameter: d }` and `drill: Some(d)` by `parse_raw_pad` (`crates/pcb-io/src/kicad/elements.rs:548-570`).
- **Fixture DRC / connectivity impact:** Because **0** THT pads in `fixtures/kicad/` have any unflashed copper layers, **0** reference tracks, **0** reference vias, and **0** reference **Filled Copper Zones** pass within barrel clearance of an unflashed inner-layer barrel, and enforcing unflashed THT barrel clearance/connectivity rules produces **zero** new DRC errors or connectivity changes across the entire fixture suite.

---

### 1.2 Cross-Crate Audit of Unflashed THT Barrel Handling

Although existing fixtures have 0 partial-layer THT pads, `pcb-io` supports `F&B.Cu` and explicit layer subsets (`crates/pcb-io/src/kicad/elements.rs:417-451`), and `BoardBuilder::add_pad` allows arbitrary `LayerSet` with `drill: Some(...)`. Current handling is **inconsistent across crates**:

| Crate / File | Lines | Feature Checked | Current Unflashed THT Barrel Behavior | Gap / Bug |
| :--- | :--- | :--- | :--- | :--- |
| `pcb-drc/src/checks.rs` | `L324-338`, `L418-460` | Track-to-Pad clearance | `pad_trees[l_idx]` only indexes pads where `pad.layers.contains(lid)`. | **Missing barrel clearance:** A foreign track on an unflashed layer can run directly through the center of a foreign THT plated barrel with **0** DRC errors. |
| `pcb-drc/src/checks.rs` | `L508-619` | Via-to-Pad clearance & **Drill Overlap** | Same-net (`L550-552`) checks **Drill Overlap** across all layers. Foreign (`L581-616`) checks flashed copper clearance if a layer is shared, `else if let Some(pad_drill) = pad.drill` checks **Drill Overlap** only (`via.drill/2 + pad_drill/2`). | **Missing barrel copper clearance:** A foreign **Blind/Buried Via** on disjoint inner layers whose copper (`via.diameter/2`) shorts or violates **Edge-to-Edge Clearance** to an unflashed THT barrel (`pad.drill/2`) passes DRC as long as drills don't collide. Also, on shared layers, `point_to_pad_closest_nm` ignores `pad.drill` if `drill > pad.shape`. |
| `pcb-drc/src/zones.rs` | `L201-246` | **Filled Copper Zone**-to-Pad clearance | Queries `pad_trees[za.layer_slot]` (flashed pads only). | **Missing barrel Anti-Pad check:** Foreign **Filled Copper Zones** flooding directly over an unflashed THT plated barrel produce **0** DRC errors (contradicting `pcb-pour/src/filler.rs:704-718` which cuts barrel **Anti-Pads**). |
| `pcb-drc/src/connectivity.rs` | `L70-109`, `L138-183`, `L235-245`, `L885-897` | **Electrical Contact** & **Stitching Via** classification | `pad_touches_zone_poly` (`L165-181`) **handles** unflashed THT barrels using `drill.half_f64() + CONTACT_EPS_NM` (and `pad_connectivity_bbox` expands for `drill`). However, `pad_touches_pad` (`L74-79`), `pad_touches_track` (`L84`), and `pad_touches_via` (`L101-106`, also used by `classify_stitching_vias_with_index` `L888`) all require `pad.layers.contains(layer)`. | Asymmetric: solid-flooded same-net **Filled Copper Zones** achieve **Electrical Contact** with unflashed THT barrels, whereas same-net tracks/vias/pads on unflashed layers do not (intentional for padless tracks/vias per IPC/KiCad, see §1.3, but diverges from `pcb-core/src/seed.rs:247`). |
| `pcb-drc/tests/drc_and_oracle.rs` | `L502-678`, `L1418-1582`, `L1767-1801` | Unit test & brute-force DRC oracle | `brute_force_check_drc` mirrors `checks.rs`/`zones.rs` exactly (`!pad.layers.contains(...)` skips Track-to-Pad and Zone-to-Pad; Via-to-Pad falls back to `DrillOverlap` only). | **Latent test conflict at line 582:** In `foreign_partial_layer_tht_reports_drill_overlap_without_double_reporting_clearance`: Case 1 (`L536-576`) asserts `via_pad_clr == 0` for a buried via (`L1..=L2`) piercing `F_THT` (`[L0, L3]`, `drill = 0.8 mm`); **Case 2 (`L579-596`, line 582)** routes `track#0(N1)` on **`LayerId(1)`** from `(2.0, 5.0)` to `(18.0, 5.0)`, passing **straight through the center `(10.0, 5.0)` of `F_THT`'s `0.8 mm` barrel** (`actual = -0.525 mm < 0.200 mm`)! Case 3 (`L620-678`) similarly routes `track#0(N3)` on `LayerId::TOP` straight through `NPTH1` (`layers = Some([])`, `drill = 1.0 mm`) at `(10.0, 5.0)`. Both pass today only because Track-to-Pad ignores unflashed/layerless barrels. |
| `pcb-core/src/seed.rs` | `L43-54`, `L191-201`, `L227-259`, `L308-327` | Pre-route `build_net_components` | Pad<->Pad (`L195`) and Pad<->Track (`L234`) require flashed `pad.layers`. Pad<->Via (`L247-255`) sets `shared_layer = pad.drill.is_some() \|\| ...` and tests `point_to_pad_distance_nm(v.position, pad)` (**flashed `pad.shape`**, not `pad.drill`!). Pad<->`PlaneTrunk` (`L317-326`) allows `pad.drill.is_some()` on unflashed layers, then calls `pad_contacts_filled_polygon(pad, fp)` (`L44-54`), which ALSO measures against **`pad.shape`** rather than `pad.drill`! | **Two bugs:** (1) Pad<->Via accepts unflashed barrel contact using `pad.shape`, disagreeing with `pcb-drc/src/connectivity.rs:101-108` (could falsely merge components and leave a net unconnected in DRC); (2) Pad<->`PlaneTrunk` checks `pad.shape` instead of `pad.drill` on unflashed layers (can falsely merge a pad whose outer ring extends past a hole perimeter while its drill barrel does not touch copper). |
| `pcb-pour/src/filler.rs` | `L662-719` | Zone fill & **Anti-Pad** carving | Explicitly handles unflashed THT barrels for both same-net (`PadConnection::None` cuts `(drill+1)/2 + req`; else solid floods) and foreign/unconnected/NPTH (`if !flashed && pad.drill.is_none() { continue; }`, cuts `(drill+1)/2 + req`). | **Reference-quality** implementation matching ADR-0007 and KiCad's anti-pad behavior. |
| `pcb-pour/src/legality.rs` | `L79-86`, `L218-260`, `L351-387` | `StaticLegalityIndex` (`is_via_legal`, `is_track_legal`) | Expands `pad_tree` AABB for `drill`. `is_via_legal` checks foreign barrel clearance (`drill/2 + copper_r + clr + eps`) and same-net drill overlap. `is_track_legal` checks `if !flashed && pad.drill.is_none() { continue; }` and enforces foreign barrel clearance `half_w + drill/2 + clr + eps` even when `!flashed`. | **Reference-quality** for full-stackup **Through-Vias** and tracks. |
| `pcb-pour/src/fanout.rs` | `L217`, `L371-389` | Pre-route **Plane Fanout** | `L217` skips `pad.drill.is_some()` as fanout sources. `L377-389` (Priority 3 shared-THT fallback) accepts any nearby same-net THT pad with `other.drill.is_some() && hits_target(other.position)` **without checking `other.layers.contains(pad_layer)`**. | **Bug for single-outer-layer / inner-only THT pads:** If an outer-layer SMD on `pad_layer` fans out by sharing a same-net THT pad that is unflashed on `pad_layer`, `pcb-drc` (`pad_touches_track`) will report an unconnected net because the escape stub lands on an unflashed layer of the THT pad. (Safe for `F&B.Cu` pads because `fanout.rs` only runs for outer-layer SMDs.) |
| `pcb-router-grid/src/` | `obstacles.rs:46-81,277-421,593-616`; `grid.rs:565-580`; `astar.rs:1109-1244,1312-1362` | Static flags, `PadObstacleGrid`, `pad_trees`, `is_stub_clear`, `resolve_pad_entries` | `visit_pad_base_cells` and `apply_net_overrides` only stamp `pad_occ_track`/`pad_occ_via` on `pad_layer_indices` (`pad.layers`). `grid.rs:565-580` builds `pad_trees[l]` on `pad.layers` only, so `is_stub_clear` (`astar.rs:1348`) skips unflashed barrels. `populate_static_obstacles` (`obstacles.rs:593-616`) stamps `STATIC_VIA_BLOCKED` on all layers for **Drill Overlap** only (`via_drill/2 + pad_drill/2 + 1.0`), not barrel copper clearance. | **Missing barrel clearance:** Foreign tracks (both A\* cells and off-grid Tier-2/neckdown stubs) can route through unflashed THT barrels; foreign **Blind/Buried Vias** on unflashed layers only avoid drill-to-drill overlap, not barrel copper clearance. `resolve_pad_entries_for_pad` (`L1111,1192,1222,1234`) correctly restricts pad entry to flashed layers. |
| `pcb-router-shape/src/` | `spatial.rs:690-715`; `narrowphase.rs:275-298,476-538,680-694`; `astar.rs:600-606,629-639,905,1206-1268,1464`; `post_opt.rs:376-383,840-868,988-995` | `StaticIndex`, narrowphase, A\*, post-opt | `pad_trees[li]` only indexes flashed pads; `drill_tree` indexes all drills. `check_segment_static_counted` (`narrowphase.rs:275-298`) never queries `drill_tree`. `check_via_static_counted` (`L476-538`) checks `drill_tree` for **Drill Overlap** only, and `pad_trees[li]` for copper clearance only on flashed layers. `has_same_net_tht_pad` (`L680-694`) checks `drill_tree` ignoring `pad.layers` (called in `post_opt.rs:988`). `astar.rs:1207-1236` properly checks `pad_layers` for routable layer transitions, but `astar.rs:905` (`allow_cross_layer_dogleg_mid`) and `astar.rs:1464` (via synthesis) only check `tht_layers.contains_key(...)` without checking `pad_layers`. | **Missing barrel clearance** in `check_segment_static_counted` (tracks) and `check_via_static_counted` (disjoint **Blind/Buried Vias**), plus no `OctEnvelope` barrel inflation on unflashed layers (`inflation.rs`). Minor `pad_layers` omission in `astar.rs:905,1464` and `narrowphase.rs:680` / `post_opt.rs:863,988`. |

---

### 1.3 Official KiCad Documentation and Behavior on Unflashed Inner-Layer THT Barrels

Per official KiCad 8/9/10 PCB Editor documentation (`docs.kicad.org` PCB Editor — Pad Properties / Padstacks, Remove Unused Pads, and Custom Design Rules):

1. **Copper-layer stripping modes (`Tools → Remove Unused Pads…` and per-pad *Copper Layers*):**
   - **All copper layers** (`*.Cu`, default): flashes the pad annular ring on every copper layer.
   - **F.Cu, B.Cu, and connected layers** (`F&B.Cu` / `(remove_unused_layers yes)` + `(keep_end_layers yes)`): retains outer-layer annular rings and removes inner-layer annular rings on layers with no track or zone connection to open inner routing channels.
   - **Connected layers only** (`(remove_unused_layers yes)` + `(keep_end_layers no)`): removes the annular ring on any layer (including outer layers) without a track or zone connection.
2. **Barrel clearance and Anti-Pads on unflashed inner layers:**
   - Removing an inner-layer annular ring removes only the *annular pad copper* — the **drilled, electroplated barrel physically pierces every layer of the stackup**.
   - **Foreign tracks, vias, and Filled Copper Zones** on an unflashed inner layer must still respect clearance to the drilled hole barrel (governed by KiCad's copper-to-hole / `hole_clearance` constraint and zone clearance, with zone filling carving an **Anti-Pad** around the drill hole + clearance). Any foreign copper intruding into the barrel or its clearance halo is a real electrical short / DRC error.
   - **Blind/Buried Vias** whose **Via Span** lies strictly on unflashed inner layers of a THT pad still intersect the THT barrel vertically across those layers, so both mechanical **Drill Overlap** (`hole_to_hole`) and copper-to-barrel **Edge-to-Edge Clearance** (`via.diameter/2 + pad.drill/2 + clearance`) apply.
3. **Same-net inner-layer copper touching an unflashed plated barrel (Electrical Contact):**
   - Physically, any same-net copper touching the electroplated barrel wall makes **Electrical Contact**.
   - For a **solid-flooded same-net Filled Copper Zone (Copper Plane)**, KiCad floods directly over an unflashed plated barrel without requiring a discrete annular ring (already modeled in `pcb-pour/src/filler.rs:667-680` and `pcb-drc/src/connectivity.rs:165-181` per ADR-0007).
   - For a **same-net track** (or thermal-relieved connection) on an inner layer, entering a padless plated barrel with zero annular ring risks drill breakout / open circuit (IPC-2221 / IPC-6012); KiCad's *"F.Cu, B.Cu, and connected layers"* mode therefore automatically **flashes/restores** the inner-layer pad whenever a track or thermal-relieved zone connects on that layer. Keeping `pcb-router-grid`, `pcb-router-shape`, and `pcb-drc/src/connectivity.rs` (`pad_touches_track`, `pad_touches_via`) from using unflashed layers as track/via landing pads is therefore physically sound — **provided** `pcb-core/src/seed.rs:247` (`Pad <-> Via`) and `pcb-pour/src/fanout.rs:377-389` (shared THT fallback) align with that exact rule, and `pcb-core/src/seed.rs:323` (`Pad <-> PlaneTrunk`) uses `pad.drill` rather than `pad.shape` on unflashed layers.

---

## 2. `Board::validate()` Routing Target vs. DRC Floor (`net.trace_width < rules.min_trace_width`)

### 2.1 Code & ADR Inspection

- **`crates/pcb-core/src/board.rs:909-920` (`effective_min_trace_width`):**
  Resolves a net's **DRC Floor** in three tiers:
  `net.min_trace_width` → `rules.min_trace_width` → `net.trace_width.unwrap_or(rules.trace_width)`.
- **`crates/pcb-core/src/board.rs:922-947` (`neckdown_width_ladder`):**
  Computes `active_w = effective_trace_width(net_id)` and `floor = if raw_floor > 0 { raw_floor } else { rules.trace_width }.min(active_w)`. The `.min(active_w)` clamp avoids a panic in `.clamp(floor, active_w)`, **but** when `net.trace_width < rules.min_trace_width` and `net.min_trace_width == None`, the ladder returns `[active_w]` which is strictly narrower than `effective_min_trace_width(net_id)` — guaranteeing a `ViolationKind::TrackWidthTooSmall` error in `pcb-drc/src/checks.rs:102-115`!
- **`crates/pcb-core/src/board.rs:1097-1104` and `L1160-1180` (`Board::validate`):**
  - Board-level (`L1097-1104`): enforces `0 <= rules.min_trace_width <= rules.trace_width`.
  - Per-net (`L1160-1180`): enforces `net.trace_width > 0` (`L1160-1169`) and `if let Some(min_w) = net.min_trace_width { 0 <= min_w <= net_target_width }` (`L1170-1180`).
  - **Gap:** When `net.min_trace_width == None`, `net.trace_width = Some(w)`, and `rules.min_trace_width = Some(board_floor)` with `w < board_floor`, `Board::validate()` returns `Ok(())` even though `effective_trace_width(net) = w < board_floor = effective_min_trace_width(net)` violates the **Routing Target** ≥ **DRC Floor** domain invariant (`GLOSSARY.md:145-147`).
- **`crates/pcb-io/src/kicad/rules.rs` & `docs/adr/0014-variable-width-routing-and-neckdown.md`:**
  `pcb-io` already actively prevents this contradiction on every import path:
  1. `.kicad_pro` named netclasses (`rules.rs:588`): `net.trace_width = eff_tw.map(|w| rules.min_trace_width.map_or(w, |f| w.max(f)));` (tested by `crates/pcb-io/tests/kicad.rs:1727-1774`).
  2. Board-level `rules_override.min_trace_width` (`rules.rs:260-269`): raises any `.kicad_pro` `net.trace_width` with `net.min_trace_width.is_none()` up to `board_floor` (tested by `crates/pcb-io/tests/kicad.rs:2005-2017`).
  3. Per-net `rules_override.nets` (`rules.rs:345-375`, `apply_net_target_and_floor`): when `net_ov.trace_width < board_floor` and `net_ov.min_trace_width.is_none()`, automatically sets `net.min_trace_width = Some(t)` so `effective_min_trace_width == t == net.trace_width` (tested by `crates/pcb-io/tests/kicad.rs:1923-1963`).
  - ADR-0014 (`docs/adr/0014-variable-width-routing-and-neckdown.md:16`) documents this exact clamping invariant for `pcb-io`.

### 2.2 Complete Inventory of `fixtures/kicad/` and Workspace Tests

| Source Audited | Count of `net.trace_width < rules.min_trace_width` with `net.min_trace_width == None` | Evidence |
| :--- | ---: | :--- |
| `fixtures/kicad/*.kicad_pro` (9 files: all except `sample_breakout`) | **0** | Every `.kicad_pro` has `min_track_width = 0.127 mm`; netclasses are `Default` (`0.25 mm`), `Power` (`0.30 mm` in `envelope_follower`, `0.50 mm` in the other 8), and `PowerInput` (`0.40 mm` in `envelope_follower`, `0.80 mm` in the other 7; omitted in `drum_sequencer_riser`). Every class satisfies `track_width >= 0.25 mm > 0.127 mm`. |
| `fixtures/kicad/manifest.json` | **0** | Contains **0** `rules` or `rules.nets` override blocks across all 10 fixture entries. |
| `fixtures/kicad/*.kicad_pcb` (10 files) | **0** | `sample_breakout.kicad_pcb` has no `.kicad_pro` (`rules.min_trace_width == None`, inferred from copper); the other 9 use `.kicad_pro` above. |
| Workspace tests (`crates/**/*.rs`, exhaustive `rg` over `min_trace_width`, `trace_width`, `add_net_with_rules`, `Net {`) | **0** | All tests setting narrow per-net `trace_width` (`board.rs:2042`, `obstacles.rs:868,870,1146,1149,1304`, `routing.rs:249,1268`, `drc/spatial.rs:166`, `grid/seed.rs:996`, `fanout.rs:2055`, `pipeline.rs:2048,2054`) leave `rules.min_trace_width == None`. `board.rs:3371-3418` sets `rules.min_trace_width = Some(Nm::ZERO)` and `narrow = 0.20 mm > 0`. All tests setting `rules.min_trace_width = Some(0.15..0.20 mm)` (`board.rs:3029`, `routing.rs:1653,1789`, `engine.rs:3079,4585,4745`, `slice3_integration.rs:183`, `escape.rs:314,523,599`, `drc_and_oracle.rs:4349,5481,5542`, `neckdown.rs:33,195`, `harness/lib.rs:955,1506,1581,1592`, `io/tests/kicad.rs:1727-2018`) have `net.trace_width >= rules.min_trace_width` or explicit `net.min_trace_width <= net.trace_width`. |

**Conclusion:** Tightening `Board::validate()` (`crates/pcb-core/src/board.rs:1170-1180`) to reject `self.effective_min_trace_width(net.id) > net_target_width` (i.e., `net.min_trace_width.is_none()` with `rules.min_trace_width > Some(net_target_width)`) will break **0** fixtures and **0** existing workspace tests, while closing the validation gap for direct `Board` callers.

---

## 3. Arc Tessellation Precision and Vertex Impact (`tessellate_arc_mm` & `Edge.Cuts` Circles)

### 3.1 Current Implementation Review (`crates/pcb-io/src/kicad/geometry.rs`)

- **`Edge.Cuts` circles (`geometry.rs:129-131`):**
  `steps = ((PI / (1.0 - (arc_tol / r).min(0.5)).acos()).ceil() as usize).clamp(16, 72)`.
  - At default `arc_tol = 0.001 mm` (`crates/pcb-io/src/kicad.rs:260`), the `72`-step cap is exceeded for any circle with `r > 0.001 / (1 - cos(π/72)) = 1.051042 mm`.
  - Also suffers from `1.0 - tol/r` precision loss when `tol/r` is tiny (replaceable with `π / (2 * asin(sqrt(tol / (2*r))))`).
- **3-point circular arcs (`tessellate_arc_mm`, `geometry.rs:199-248`):**
  - **Absolute `x² + y²` cancellation (`L209-219`):** Computes `s1 = x1*x1 + y1*y1`, `sm = xm*xm + ym*ym`, `s2 = x2*x2 + y2*y2` in unshifted KiCad sheet coordinates (typically `100–300 mm`, where `s1 ~ 10⁴–10⁵ mm²`), then subtracts large nearly-equal terms and divides by `d` (which can be `10⁻²` to `10⁻¹⁰`). Shifting `start` to `(0, 0)` (`ax = xm - x1, ay = ym - y1, bx = x2 - x1, by = y2 - y1`) eliminates origin-offset cancellation.
  - **Hard step cap `64` and `max_step_ang.max(1e-3)` (`L233-238`):** `steps = ((sweep.abs() / max_step_ang.max(1e-3)).ceil() as usize).clamp(4, 64)`. At `tol = 0.001 mm`, `steps = 64` exceeds `0.001 mm` sagitta whenever `r > 13.281 mm` on a 90° arc, `r > 3.320 mm` on a 180° arc, or `r > 0.830 mm` on a ~360° arc.

### 3.2 Empirical Scan Across All 10 `fixtures/kicad/` Boards (`tol = 0.001 mm`)

Every arc and circle parsed by `pcb-io` was extracted across all categories: `Edge.Cuts` (`gr_arc`, `fp_arc`, `gr_circle`, `fp_circle`, `gr_poly`/`fp_poly` `(arc ...)`), copper tracks (`(arc ...)`), keepouts (board & footprint `(zone ... (keepout ...))`), zone outlines (`(zone ... (polygon ...))`), and filled copper/teardrop polygons (`(filled_polygon ...)`). Ground-truth circumcenters and radii were computed in 60-digit `Decimal` arithmetic.

| Fixture | Parsed Arcs (Category) | Ignored Non-Edge `gr_arc`/`fp_arc` | `r` Range (mm) | Arcs Hitting `64` Cap / Fallback | Current Arc Verts | Centered Verts (Uncapped / 256 / 512 / 1024) | Vertex Delta | Worst Chord Error Today (mm) | Worst Chord Error Centered (mm) | Worst Vertex Radial Error Today (mm) | Worst Vertex Radial Error Centered (mm) |
| :--- | :--- | ---: | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `combined_unit` | 3,315 (copper track) | 29 | 0.156778 – 1.000005 | 0 / 0 | 30,397 | 30,397 (all caps) | **0** | 0.0009867358 | 0.0009867358 | `2.295e-10` | `7.46e-15` |
| `drum_sequencer` | 1,518 (copper track) | 15 | 0.153623 – 1.000005 | 0 / 0 | 14,689 | 14,689 (all caps) | **0** | **0.0009985782** | **0.0009985782** | `1.492e-10` | `2.61e-14` |
| `drum_sequencer_riser` | 53 (copper track) | 0 | 0.230000 – 1.000005 | 0 / 0 | 454 | 454 (all caps) | **0** | 0.0009517800 | 0.0009517800 | `6.051e-11` | `2.06e-14` |
| `envelope_follower` | 0 | 5 | — | 0 / 0 | 0 | 0 (all caps) | **0** | 0.0 | 0.0 | 0.0 | 0.0 |
| `fm_drum` | 711 (copper track) | 5 | 0.156778 – 1.000005 | 0 / 0 | 6,658 | 6,658 (all caps) | **0** | 0.0009857598 | 0.0009857598 | `6.747e-11` | `1.38e-14` |
| `hi_hat` | 899 (copper track) | 5 | 0.156778 – 1.000005 | 0 / 0 | 8,113 | 8,113 (all caps) | **0** | 0.0009867286 | 0.0009867286 | `7.967e-11` | `2.02e-14` |
| `kick_drum` | 382 (copper track) | 5 | 0.156778 – 1.000005 | 0 / 0 | 3,525 | 3,525 (all caps) | **0** | 0.0009857598 | 0.0009857598 | `5.465e-11` | `3.12e-14` |
| `output_mixer_2` | 437 (copper track) | 5 | 0.156778 – 1.000009 | 0 / 0 | 4,104 | 4,104 (all caps) | **0** | 0.0009857598 | 0.0009857598 | `7.192e-11` | `3.12e-14` |
| `sample_breakout` | 1 (`Edge.Cuts` `gr_arc`) | 0 | 2.000046 | 0 / 0 | 26 | 26 (all caps) | **0** | 0.0009868439 | 0.0009868439 | `9.551e-14` | `1.42e-14` |
| `snare_drum` | 512 (copper track) | 9 | 0.156778 – 1.000006 | 0 / 0 | 4,781 | 4,781 (all caps) | **0** | 0.0009857598 | 0.0009857598 | `7.039e-11` | `3.12e-14` |
| **Total Arcs** | **7,828** (`7,827` track + `1` `Edge.Cuts`) | **78** | **0.153623 – 2.000046** | **0 / 0** | **72,747** | **72,747 (all caps)** | **0** | **0.0009985782** | **0.0009985782** | **`2.295e-10`** | **`3.12e-14`** |

**`Edge.Cuts` Circles Across All 10 Fixtures:**
- Only `sample_breakout` contains an `Edge.Cuts` circle (`1` `gr_circle`, `r = 1.0 mm`, `raw_steps = 71`, `steps = 71`, exact chord sagitta error = **`0.0009787735 mm`**).
- All 9 Konstruct-8 / Eurorack fixtures contain `0` `Edge.Cuts` circles, `0` `Edge.Cuts` arcs, `0` keepout arcs, and `0` zone/filled-polygon arcs.
- **Total circle vertex delta = `0`** (`71` → `71`) across uncapped, `256`, `512`, and `1024` caps.

**Worst-case fixture witnesses:**
- **Worst fixture chord sagitta error (both current and centered):** `drum_sequencer` `arc#1190` (`B.Cu`, net `CLK_CMP_REF`, `r = 0.776323 mm`, `8` steps): `0.0009985782488 mm` (current) vs. `0.0009985782466 mm` (centered) — strictly within `0.001 mm` tolerance.
- **Worst fixture circumcenter/vertex radial cancellation error today:** `combined_unit` `arc#1771` (`B.Cu`, net `M_PHONES_TIP_DRV`, near `(283.0, 116.355) mm`, `r = 0.253490 mm`, `d = -0.007488`): **`2.2947e-10 mm`** (`0.229 pm`) today vs. **`3.12e-14 mm`** centered (~7,350× reduction).

### 3.3 Analytical Precision Thresholds Beyond Current Fixtures (Why Centered-Frame + Higher Caps Still Matter)

While the 10 existing fixtures only contain small-radius track fillets (`r <= 1.0 mm`) and one `r = 1.0 mm` cutout (`71` steps — just 1 step below the `72` cap), real-world circular boards, curved `Edge.Cuts` outlines, mounting cutouts (`r > 1.05 mm`), and large-coordinate shallow arcs immediately hit both defects:

#### Cap-induced sagitta error at `tol = 0.001 mm`

| Arc / Circle Sweep | Cap `64` (current arc) | Cap `72` (current circle) | Cap `256` | Cap `512` | Cap `1024` |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **90° arc** (`max r` for `≤ 0.001 mm` / err at `r = 50 mm`) | `13.281 mm` / `0.003765 mm` | `16.808 mm` / `0.002975 mm` | `212.486 mm` / `0.000235 mm` | `849.944 mm` / `0.000059 mm` | `3,399.775 mm` / `0.000015 mm` |
| **180° arc** (`max r` for `≤ 0.001 mm` / err at `r = 50 mm`) | `3.320 mm` / `0.015059 mm` | `4.202 mm` / `0.011899 mm` | `53.122 mm` / `0.000941 mm` | `212.486 mm` / `0.000235 mm` | `849.944 mm` / `0.000059 mm` |
| **360° circle** (`max r` for `≤ 0.001 mm` / err at `r = 50 mm`) | `0.830 mm` / `0.060227 mm` | **`1.051 mm` / `0.047589 mm`** | `13.281 mm` / `0.003765 mm` | `53.122 mm` / `0.000941 mm` | `212.486 mm` / `0.000235 mm` |

- Even a standard **M3 circular `Edge.Cuts` cutout (`r = 1.6 mm`)** hits the `72` cap today (`0.001522 mm` sagitta, `1.52×` over tolerance); a **50 mm radius circular board** (`100 mm` diameter) suffers **`0.047589 mm`** (`47.6×` over tolerance) for `gr_circle` and **`0.05989 mm`** (`59.9×` over tolerance) for a 359° `gr_arc`.
- Raising the cap to **`512`** (or **`1024`** for full circles) keeps any circular board up to `106 mm` (`425 mm` at `1024`) diameter within `0.001 mm` sagitta, while adding **0 vertices** across all 10 existing fixtures.

#### Origin-offset `x² + y²` cancellation error on small-angle arcs

| Synthetic Arc (at KiCad sheet coords) | `d` | Current (`x² + y²`) Center/Radius Error | Centered-Frame Error |
| :--- | :--- | :--- | :--- |
| `r = 0.2 mm`, `0.15°` sweep at `(200, 150) mm` | `1.794e-10` | `Δr = 9.0e-6 mm` (`9 nm`, `cx/cy` off `~7 nm`) | `< 1e-13 mm` |
| `r = 5.0 mm`, `0.05°` sweep at `(500, 500) mm` | `4.154e-9` | `Δr = 2.6e-5 mm` (`26 nm`, `cx` off `31 nm`) | `< 1e-13 mm` |
| `r = 0.05 mm`, `1.0°` sweep at `(1000, 1000) mm` | `3.323e-9` | `Δr = 3.3e-5 mm` (`33 nm`, `cx/cy` off `25 nm`) | `< 1e-13 mm` |

Shifting `start` to `(0, 0)` before computing `(ux, uy)` and using `4.0 * (tol_mm / (2.0 * r)).min(1.0).sqrt().asin()` for `max_step_ang` removes both cancellation mechanisms at zero runtime cost and zero fixture vertex impact.
