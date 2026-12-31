# KiCad 10 Hole Clearance, Per-Netclass Via, Local Clearance, Geometry & Thermal-Spoke Rules

- **Issue:** [#313](https://github.com/domesticmouse/pcb-router-rs/issues/313) (Wayfinder map [#311](https://github.com/domesticmouse/pcb-router-rs/issues/311))
- **Date:** 2026-12-30
- **Baseline commit:** `3cb8ec6` (`main`, post-`#259`)
- **Primary sources:**
  - Empirical oracle: local `kicad-cli 10.0.1` (`kicad-cli pcb drc --format json --all-track-errors --severity-all [--refill-zones]`) run on minimal synthetic `.kicad_pcb` + `.kicad_pro` test cases.
  - Repository KiCad 10 fixtures: [`fixtures/kicad/combined_unit.kicad_pro`](../../fixtures/kicad/combined_unit.kicad_pro), [`fixtures/kicad/combined_unit.kicad_pcb`](../../fixtures/kicad/combined_unit.kicad_pcb), [`fixtures/kicad/envelope_follower.kicad_pcb`](../../fixtures/kicad/envelope_follower.kicad_pcb), [`fixtures/kicad/hi_hat.kicad_pcb`](../../fixtures/kicad/hi_hat.kicad_pcb).
  - Post-`#259` codebase: [`crates/pcb-core`](../../crates/pcb-core/src), [`crates/pcb-io`](../../crates/pcb-io/src), [`crates/pcb-drc`](../../crates/pcb-drc/src), [`crates/pcb-pour`](../../crates/pcb-pour/src), [`crates/pcb-router-grid`](../../crates/pcb-router-grid/src), [`crates/pcb-router-shape`](../../crates/pcb-router-shape/src).

---

## 1. Hole-to-Copper (`min_hole_clearance`) & Hole-to-Hole (`min_hole_to_hole`)

### 1.1 `.kicad_pro` Encoding & Fixture Defaults

Every KiCad 10 `.kicad_pro` fixture in `fixtures/kicad/` declares both constraints under `board.design_settings.rules` and their severities under `board.design_settings.rule_severities` (e.g., [`combined_unit.kicad_pro#L79-L81`](../../fixtures/kicad/combined_unit.kicad_pro#L79-L81), [`#L131-L132`](../../fixtures/kicad/combined_unit.kicad_pro#L131-L132)):

```json
"rule_severities": {
  "hole_clearance": "error",
  "hole_to_hole": "warning",
  "holes_co_located": "warning"
},
"rules": {
  "min_hole_clearance": 0.25,
  "min_hole_to_hole": 0.25
}
```

Currently `KicadProRules` in [`crates/pcb-io/src/kicad/rules.rs#L30-L45`](../../crates/pcb-io/src/kicad/rules.rs#L30-L45) parses neither field, and `DesignRules` in [`crates/pcb-core/src/board/types.rs#L397-L427`](../../crates/pcb-core/src/board/types.rs#L397-L427) has no fields for them.

### 1.2 Empirical KiCad 10.0.1 Semantics

Verified against `kicad-cli 10.0.1 pcb drc --format json`:

| Rule | Measurement Formula | Same-Net vs. Diff-Net | Applicable Drill Pairs / Features | Empirical Proof (`kicad-cli 10.0.1`) |
|---|---|---|---|---|
| `min_hole_clearance` (`hole_clearance`) | **Drill edge to copper edge** (`dist(drill_edge, copper_edge) >= min_hole_clearance`) | **Different-net only** (including netless NPTH vs. any net copper). Never fires against same-net copper, even on an unflashed inner layer. | **NPTH**, **PTH**, and **Via** drill barrels vs. foreign **tracks, pads, vias, copper graphics, and filled zones** on any layer spanned by the drill. Independent of pad annular ring: even when copper-to-copper clearance passes (`0.25 mm >= 0.20 mm`), `hole_clearance` fires if `dist(drill_edge, foreign_copper_edge) < min_hole_clearance`. | `A1`: NPTH (`Ø1.0`) vs track at `0.20 mm` → `hole_clearance` (`0.20 < 0.25`); at `0.26 mm` → pass.<br>`A2`: PTH (`Ø1.0` drill, `Ø1.4` pad, `NET_A`) vs `NET_B` track at pad gap `0.25 mm` (OK) and drill gap `0.45 mm` (`< 0.50`) → `hole_clearance`.<br>`A3`: PTH (`remove_unused_layers yes`) on `In1.Cu` vs same-net track at `0.20 mm` → pass; vs foreign track at `0.45 mm` → `hole_clearance`.<br>`A4`: Via (`Ø0.6`/`Ø0.3`) vs foreign track at pad gap `0.25 mm` (OK) and drill gap `0.40 mm` (`< 0.50`) → `hole_clearance`. |
| `min_hole_to_hole` (`hole_to_hole`) | **Drill edge to drill edge** (`dist(drill_a, drill_b) >= min_hole_to_hole`; KiCad applies a `0.5 µm` epsilon tolerance, reporting e.g. `min 0.4995 mm` for `0.50 mm`) | **Both same-net AND different-net** (purely mechanical drill-breakout / resin-cracking constraint). | **All drilled hole pairs whose layer spans overlap**: via–via, via–PTH, via–NPTH, PTH–PTH, PTH–NPTH, NPTH–NPTH. **Does NOT fire** on blind/buried vias with **disjoint** layer spans (e.g., `F.Cu–In1.Cu` vs `In2.Cu–B.Cu`). | `A5`: Fired `hole_to_hole` on same-net via–via (`0.20 mm`), diff-net via–via (`0.42 mm` even though copper clearance `0.22 >= 0.20` passed), same-net via–PTH (`0.20 mm`), and NPTH–NPTH (`0.20 mm`).<br>`A5b`/`A5c`: Disjoint blind vias (`F.Cu–In1.Cu` vs `In2.Cu–B.Cu`) at `0.10 mm` hole gap → **0 violations**. |
| `holes_co_located` | Two drills sharing the same center (`dist == 0`) with overlapping layer spans | Both same-net and diff-net | Overlapping drills (`0 < center_dist < r1 + r2`) emit `hole_to_hole (actual 0.0000 mm)`; exact co-located centers (`center_dist == 0`) emit `holes_co_located`. | `A6`: Same-net vias at `0.10 mm` center distance (`r1+r2=0.30`) → `hole_to_hole (actual 0.0000 mm)`; at `0.00 mm` → `holes_co_located`. |

### 1.3 Interaction with `pcb-drc`'s Existing `DrillOverlap`

In [`crates/pcb-drc/src/checks.rs#L561-L591`](../../crates/pcb-drc/src/checks.rs#L561-L591) and [`#L696-L723`](../../crates/pcb-drc/src/checks.rs#L696-L723), `pcb-drc` currently checks:
- **Same-net** `via <-> drilled pad` and `via <-> via` (with overlapping spans) for `center_dist < r_drill_a + r_drill_b`, emitting `ViolationKind::DrillOverlap` (equivalent to `min_hole_to_hole = 0`).
- **Foreign** `via <-> pad` and `track <-> pad` only against copper `effective_clearance` (measuring from `pad.drill / 2` on unflashed layers per `#259`, and `pad.shape ∪ pad.drill` on flashed layers — see [`checks.rs#L628-L654`](../../crates/pcb-drc/src/checks.rs#L628-L654)).

**Gaps & design alignment:**
1. **`min_hole_clearance`:** When `min_hole_clearance > effective_clearance(net_a, net_b)`, foreign tracks, vias, pads, and filled zones can pass copper clearance yet fail KiCad `hole_clearance` against a PTH, NPTH, or via drill barrel. Checking `dist(drill_edge, foreign_copper_edge) >= min_hole_clearance` closes this cleanly on both flashed and unflashed layers.
2. **`min_hole_to_hole` vs. `DrillOverlap`:** `DrillOverlap` (`actual_edge_sep < 0`, i.e. drills physically intersect) is the `0 mm` floor of `hole_to_hole`. When `min_hole_to_hole > 0`:
   - Physical overlap (`center_dist < r_a + r_b`) can either remain `DrillOverlap` (`Severity::Error`) or be unified with a `HoleToHole` violation (`actual_nm = (center_dist - r_a - r_b).max(0)` vs `required_nm = min_hole_to_hole`), taking care **not** to double-report the same pair.
   - Note that KiCad's default severity in all 9 repo fixtures is `hole_clearance: "error"` and `hole_to_hole: "warning"` (while overlapping drills are always physically unmanufacturable and should remain `Error`).
   - Also check **all** overlapping-span hole pairs (including `via <-> foreign via`, `via <-> foreign PTH/NPTH`, and `pad <-> pad` if validating input boards, though input pad-to-pad checks are typically scoped to routed features in `pcb-drc`).

---

## 2. Per-Netclass `via_diameter` and `via_drill`

### 2.1 Multi-Netclass Precedence & DRC Floor Interaction

In `.kicad_pro`, `net_settings.classes[]` defines per-class `via_diameter` and `via_drill` (nullable `f64` mm; e.g., [`combined_unit.kicad_pro#L256-L315`](../../fixtures/kicad/combined_unit.kicad_pro#L256-L315)).

1. **Multi-class resolution:** Identical to `track_width` and `clearance` already implemented in [`crates/pcb-io/src/kicad/rules.rs#L533-L614`](../../crates/pcb-io/src/kicad/rules.rs#L533-L614): collect all matching named classes (from KiCad 6 `classes[].nets`, KiCad 7–10 `netclass_patterns`, and KiCad 8–10 `netclass_assignments`), sort by ascending `priority` (lower integer = higher priority, deterministic class-name tie-breaker), and resolve **field-by-field** — the first non-`null` `via_diameter` wins, the first non-`null` `via_drill` wins independently, falling back to `"Default"` (`rules.via_diameter` / `rules.via_drill`) when all matched classes leave a field `null`.
2. **Interaction with DRC Floor (`min_via_diameter`, `min_through_hole_diameter`, `min_via_annular_width`):**
   - **Empirically verified (`B1_netclass_via_vs_drc_floor`):** With net `NET_A` assigned to netclass `Power` (`via_diameter: 1.0`, `via_drill: 0.5`) and board constraints `min_via_diameter: 0.45`, `min_through_hole_diameter: 0.30`, `min_via_annular_width: 0.10`:
     - A `0.60 / 0.30 mm` via on `NET_A` **PASSES** KiCad 10 DRC with **0 violations**.
     - A `0.40 / 0.30 mm` via on `NET_A` **FAILS** with `via_diameter (min 0.4500 mm; actual 0.4000 mm)` and `annular_width (min 0.1000 mm; actual 0.0500 mm)`.
   - **Conclusion:** Just like `track_width` (ADR-0001 / **Routing Target** vs. **DRC Floor**), per-netclass `via_diameter` and `via_drill` are **Routing Targets** (preferred sizes for newly placed vias on that net), NOT hard DRC floors. Hard via validation in `pcb-drc` continues to enforce board `min_via_diameter`, `min_via_drill` (`min_through_hole_diameter`), and `min_via_annular_ring` (`min_via_annular_width`).
   - **Target clamping on import:** When importing a netclass's `via_diameter` / `via_drill`, clamp targets against the board DRC Floors exactly as `"Default"` is clamped in [`rules.rs#L520-L530`](../../crates/pcb-io/src/kicad/rules.rs#L520-L530):
     - `eff_drill = raw_drill.max(min_via_drill)`
     - `eff_diam = raw_diam.max(min_via_diameter).max(eff_drill + 2 * min_via_annular_ring)`
     - Enforce invariant `eff_drill < eff_diam` (matching `Board::validate()` in [`crates/pcb-core/src/board/validate.rs`](../../crates/pcb-core/src/board/validate.rs)).

### 2.2 Complete Codebase Touchpoint Inventory

Every non-test consumer of `via_diameter` / `via_drill` across all 6 crates:

| Crate | File & Lines | Current Usage | Required Change for Per-Net Vias |
|---|---|---|---|
| `pcb-core` | [`board/types.rs#L84-L108`](../../crates/pcb-core/src/board/types.rs#L84-L108) | `Net` has `trace_width`, `min_trace_width`, `clearance` — no via fields. | Add `pub via_diameter: Option<Nm>` and `pub via_drill: Option<Nm>` on `Net`. |
| `pcb-core` | [`board.rs#L114-L133`](../../crates/pcb-core/src/board.rs#L114-L133) | `effective_trace_width`, `effective_min_trace_width`, `effective_clearance`. | Add `Board::effective_via_diameter(&self, id: NetId) -> Nm` and `Board::effective_via_drill(&self, id: NetId) -> Nm`. |
| `pcb-core` | [`board/validate.rs`](../../crates/pcb-core/src/board/validate.rs) | Validates `rules.via_drill < rules.via_diameter` and per-net `trace_width`/`clearance`. | Validate per-net `via_diameter > 0`, `via_drill > 0`, and effective `via_drill < via_diameter` (resolved against board defaults). |
| `pcb-io` | [`kicad/rules.rs#L422-L426`](../../crates/pcb-io/src/kicad/rules.rs#L422-L426), [`#L492-L505`](../../crates/pcb-io/src/kicad/rules.rs#L492-L505), [`#L597-L610`](../../crates/pcb-io/src/kicad/rules.rs#L597-L610) | `ParsedNetClass` drops `via_diameter` and `via_drill` for all non-`"Default"` classes; `NetRulesOverride` has no via overrides. | Retain `via_diameter: Option<Nm>` and `via_drill: Option<Nm>` in `ParsedNetClass`, resolve per-net in priority order, clamp against board DRC floors, and optionally expose on `NetRulesOverride`. |
| `pcb-drc` | [`checks.rs#L207-L228`](../../crates/pcb-drc/src/checks.rs#L207-L228) | Checks `via.diameter >= effective_min_via_diameter()`, `via.drill >= effective_min_via_drill()`, `annular >= effective_min_via_annular_ring()`. | **Already matches KiCad 10 DRC Floor semantics** (no per-net floor override needed unless explicitly desired later). |
| `pcb-pour` | [`legality.rs#L546-L547`](../../crates/pcb-pour/src/legality.rs#L546-L547), [`#L579-L580`](../../crates/pcb-pour/src/legality.rs#L579-L580), [`#L852-L853`](../../crates/pcb-pour/src/legality.rs#L852-L853)<br>[`filler.rs#L251`](../../crates/pcb-pour/src/filler.rs#L251)<br>[`stitch.rs#L52-L53`](../../crates/pcb-pour/src/stitch.rs#L52-L53), [`#L90-L92`](../../crates/pcb-pour/src/stitch.rs#L90-L92)<br>[`fanout.rs#L331-L335`](../../crates/pcb-pour/src/fanout.rs#L331-L335)<br>[`recovery.rs#L286-L294`](../../crates/pcb-pour/src/recovery.rs#L286-L294)<br>[`emi/fence.rs#L103`](../../crates/pcb-pour/src/emi/fence.rs#L103), [`emi/return_path.rs#L221`](../../crates/pcb-pour/src/emi/return_path.rs#L221), [`emi/index.rs#L375`](../../crates/pcb-pour/src/emi/index.rs#L375) | All pour-generated vias (plane fanout, recovery, stitching, EMI return-path/fence/grid) and their legality/clearance checks hardcode `board.rules.via_diameter` and `board.rules.via_drill`. | Replace `board.rules.via_diameter` / `via_drill` with `board.effective_via_diameter(net_id)` / `board.effective_via_drill(net_id)` wherever a net is known (fanout, recovery, stitch, EMI target net, and `ViaLegalityChecker` per-net queries). |
| `pcb-router-grid` | [`obstacles.rs#L152`](../../crates/pcb-router-grid/src/obstacles.rs#L152), [`#L382`](../../crates/pcb-router-grid/src/obstacles.rs#L382), [`#L491`](../../crates/pcb-router-grid/src/obstacles.rs#L491), [`#L888`](../../crates/pcb-router-grid/src/obstacles.rs#L888), [`#L1076-L1080`](../../crates/pcb-router-grid/src/obstacles.rs#L1076-L1080)<br>[`seed.rs#L115`](../../crates/pcb-router-grid/src/seed.rs#L115), [`#L153`](../../crates/pcb-router-grid/src/seed.rs#L153), [`#L257`](../../crates/pcb-router-grid/src/seed.rs#L257), [`#L394`](../../crates/pcb-router-grid/src/seed.rs#L394), [`#L499`](../../crates/pcb-router-grid/src/seed.rs#L499)<br>[`astar/net_route.rs#L230`](../../crates/pcb-router-grid/src/astar/net_route.rs#L230), [`astar/search.rs#L329`](../../crates/pcb-router-grid/src/astar/search.rs#L329) | Static `pad_occ_via`, `halo_via_drill`, and `seed.rs` fixed-copper via stamping assume a single global `board.rules.via_diameter` and `board.rules.via_drill`. | Mirror the existing per-net `active_w` / `active_clr` expansion & lazy-BVH pattern (`can_expand_any_clearance` / `can_shrink_track_clearance`): stamp static halos at `board.rules.via_diameter`/`via_drill`, expand dynamically when a net has larger `effective_via_diameter`/`effective_via_drill`, and emit vias with `effective_via_diameter(net)` / `effective_via_drill(net)`. |
| `pcb-router-shape` | [`astar/search.rs#L102-L103`](../../crates/pcb-router-shape/src/astar/search.rs#L102-L103)<br>[`astar/expand.rs#L225`](../../crates/pcb-router-shape/src/astar/expand.rs#L225), [`#L615`](../../crates/pcb-router-shape/src/astar/expand.rs#L615), [`#L625`](../../crates/pcb-router-shape/src/astar/expand.rs#L625)<br>[`engine/trunks.rs#L36`](../../crates/pcb-router-shape/src/engine/trunks.rs#L36), [`#L197`](../../crates/pcb-router-shape/src/engine/trunks.rs#L197), [`#L220`](../../crates/pcb-router-shape/src/engine/trunks.rs#L220), [`#L269`](../../crates/pcb-router-shape/src/engine/trunks.rs#L269)<br>[`post_opt.rs#L573-L574`](../../crates/pcb-router-shape/src/post_opt.rs#L573-L574) | `astar/search.rs` already threads `self.via_diam` / `self.via_drill` into `expand.rs`, `evaluator.rs`, and `narrowphase.rs`, and `trunks.rs` threads `cfg.via_drill` — it simply initializes them from `board.rules.via_*` instead of per-net lookups. | Straightforward: initialize `via_diam` / `via_drill` from `board.effective_via_diameter(net_id)` / `board.effective_via_drill(net_id)` in `astar/search.rs`, `engine/trunks.rs`, and `post_opt.rs`. |

---

## 3. Local Pad & Footprint `(clearance ...)` Overrides

### 3.1 `.kicad_pcb` Encoding

Both footprints and individual pads support a local `(clearance <mm>)` S-expression child:
- Footprint-level: `(footprint "..." ... (clearance 0.5) (pad ...))`
- Pad-level: `(pad "1" ... (clearance 0.6))` (present in repo fixtures, e.g. fiducial pads in [`fixtures/kicad/hi_hat.kicad_pcb#L7146-L7153`](../../fixtures/kicad/hi_hat.kicad_pcb#L7146-L7153) and [`combined_unit.kicad_pcb`](../../fixtures/kicad/combined_unit.kicad_pcb)).
- Note: `(clearance 0)` means "inherit / no local override" in KiCad `.kicad_pcb` files (KiCad omits `(clearance ...)` or writes `0` when unset; only positive values override).

### 3.2 Empirical KiCad 10.0.1 Precedence & Pairwise Evaluation

Verified via experiments `C1_pad_local_clearance`, `C2_fp_vs_pad_and_pairwise_clearance`, and `C3b_hv_netclass_and_local_pad`:

1. **Rule-tier precedence (highest to lowest):**
   1. Custom `.kicad_dru` rules (not modeled; `pcb-io` already warns when a `.kicad_dru` exists)
   2. **Pad local `(clearance X)`**
   3. **Footprint local `(clearance X)`** (used when pad has no local override)
   4. **Netclass `clearance`** (resolved by priority, falling back to `"Default"`)
   5. **Hard floor:** `board.design_settings.rules.min_clearance` ALWAYS clamps the result from below (`C1`: pad `(clearance 0.08)` with `min_clearance: 0.15` still failed at `0.12 mm` with `board minimum clearance 0.1500 mm`).
2. **CRITICAL subtlety — Local pad/footprint clearance overrides netclass in BOTH directions (even against a foreign net's larger netclass!):**
   - `C1`: Pad `(clearance 0.50)` vs `Default` (`0.20`) track at `0.30 mm` → **FAIL** (`pad clearance 0.5000 mm`).
   - `C2`: Footprint `(clearance 0.50)` with Pad 1 (no local clearance) vs track at `0.30 mm` → **FAIL** (`footprint clearance 0.5000 mm`); Pad 2 on the same footprint with `(clearance 0.12)` vs track at `0.15 mm` → **PASS** (pad overrides footprint!).
   - `C3b`: Pad `(clearance 0.12)` on `NET_A` vs track on `NET_HV` (named netclass `HV` with `clearance: 0.30`, board `min_clearance: 0.10`):
     - Normal pad (no local clearance) on `NET_A` vs `NET_HV` track at `0.20 mm` → **FAIL** (`netclass 'HV' clearance 0.3000 mm`).
     - Pad with `(clearance 0.12)` on `NET_A` vs `NET_HV` track at `0.20 mm` → **PASS**!
     - Same pad vs `NET_HV` track at `0.11 mm` → **FAIL** (`pad clearance 0.1200 mm; actual 0.1100 mm`)!
   - **Why:** In KiCad 10's `DRC_ENGINE`, local pad/footprint clearance sits in a higher rule-priority tier than netclass rules. When evaluating a pair `(A, B)`:
     - If **both** `A` and `B` have a local pad/footprint override, the required clearance is `max(board_min_clearance, local(A), local(B))` (`C2`: pad `0.50` vs pad `0.12` at `0.30 mm` → **FAIL** `pad clearance 0.5000 mm`).
     - If **only one** item (say `A`) has a local pad/footprint override and `B` only has a netclass clearance, KiCad's higher-tier local rule on `A` **wins over `B`'s netclass** (`max(board_min_clearance, local(A))`), allowing fine-pitch IC pads with local tight clearance to route out even next to wider-clearance nets, while never dropping below `board.min_clearance`.
     - If **neither** has a local override, `max(board_min_clearance, netclass(A), netclass(B))` applies (matching `Board::effective_clearance` in [`crates/pcb-core/src/board.rs#L160-L167`](../../crates/pcb-core/src/board.rs#L160-L167)).

> **Design implication for #316:** Flattening `(clearance ...)` onto `Pad::clearance: Option<Nm>` (pad-level overriding footprint-level, matching `Pad::zone_connect` in [`elements.rs#L649-L651`](../../crates/pcb-io/src/kicad/elements.rs#L649-L651)) is clean and lossless. Decide in `#316` whether `pcb-core`/`pcb-drc` should adopt KiCad's exact tier-override semantics (local pad overrides foreign netclass down to `min_clearance`) or a conservative `max(local, netclass)` (which avoids false passes on HV nets but would false-fail fine-pitch pads that intentionally lower local clearance below `Default`).

---

## 4. Geometry & KiCad 9/10 Padstack Fidelity

### 4.1 Slotted / Oval Drills `(drill oval a b)`

- **Fixture evidence:** [`fixtures/kicad/envelope_follower.kicad_pcb`](../../fixtures/kicad/envelope_follower.kicad_pcb) contains 8 THT oval-drill mounting tabs (lines 438–453, 839–854, 1932–1947, 3832–3847):
  ```lisp
  (pad "" thru_hole oval
    (at 7.5 -2.3 90)
    (size 2.72 3.24)
    (drill oval 1.1 1.8)
    (layers "*.Cu" "*.Mask")
    (remove_unused_layers no))
  ```
- **Current behavior:** [`parse_pad_drill_mm`](../../crates/pcb-io/src/kicad/elements.rs#L676-L686) collapses `(drill oval a b)` to `a.max(b)` (`1.8 mm` circle instead of `1.1 × 1.8 mm` capsule), inflating the narrow axis by `0.7 mm` (`1.64×`).
- **Empirical KiCad 10.0.1 orientation & rotation (`D1_oval_drill_orientation`):**
  - `a` is the drill extent along **pad-local X**; `b` is the drill extent along **pad-local Y**.
  - The oval drill **rotates with the pad's `rotation_mdeg`** (`P0` at `rot=0` had `hole_clearance = 0.20 mm` at `Δx = 0.5 + 0.1 + 0.2 = 0.80` and `Δy = 1.0 + 0.1 + 0.2 = 1.30`; `P90` at `rot=90°` had `hole_clearance = 0.20 mm` at `Δx = 1.30` and `Δy = 0.80`).
  - **Bonus empirical finding:** KiCad 10 also evaluates `copper_edge_clearance` against NPTH oval slots (treating unplated slots as routed board cutouts!).
- **Exact capsule/stadium math (already in `pcb-core`!):**
  - An oval drill `(width = a, height = b)` is mathematically identical to `PadShape::Oval { width: a, height: b }` centered at `pad.position` with rotation `pad.rotation_mdeg`:
    - If `a >= b`: radius `r = b / 2`, spine segment `[(-h, 0), (+h, 0)]` where `h = (a - b) / 2`.
    - If `b > a`: radius `r = a / 2`, spine segment `[(0, -h), (0, +h)]` where `h = (b - a) / 2`.
  - [`crates/pcb-core/src/distance/pad.rs#L144-L163`](../../crates/pcb-core/src/distance/pad.rs#L144-L163) (`PadCore::from_shape`) **already implements exact rotated capsule distance** (point-to-capsule, segment-to-capsule, capsule-to-capsule, with exact cardinal-rotation fast paths). Representing `Pad::drill` as an enum `DrillShape::Circle(Nm) | DrillShape::Oval { width: Nm, height: Nm }` (or `PadDrill`) can directly reuse `PadCore::Capsule` across `pcb-core`, `pcb-drc`, `pcb-pour`, and both routers.

### 4.2 Pad Copper `(offset ox oy)`

- **KiCad encoding:** Child of `(drill ...)` in `.kicad_pcb`: `(drill 1.0 (offset 0.5 0))` or `(drill oval 1.0 1.8 (offset 0.5 0))`.
- **Empirical KiCad 10.0.1 sign & rotation convention (`D2_pad_drill_offset`):**
  - The **drill center** stays at the pad's `(at x y rot)` anchor.
  - `(offset ox oy)` shifts the **copper pad shape** by `(+ox, +oy)` in **pad-local KiCad coordinates** (+X right, +Y down), rotated by the pad's rotation `rot` (CCW on screen):
    - Verified at `rot = 0°`: `(offset 0.5 0)` shifted the `2.0 × 2.0` copper pad `+0.5 mm` in `+X` (right edge at `11.5`, violating the track at `x = 11.75` with `actual 0.15 mm`, and producing `annular_width = 0.0000 mm` on the left edge).
    - Verified at `rot = 90°`: `(offset 0.5 0)` shifted the copper pad `-0.5 mm` in KiCad Y (`+0.5 mm` in `pcb-core` math +Y up), violating the track at `y = 8.25` with `actual 0.15 mm`.
  - **Coordinate conversion to `pcb-core` (+Y up):** Since `pcb-io` flips Y (`y_math = max_y - y_kicad`) while preserving CCW `rotation_mdeg`, pad-local offset becomes `(ox_math, oy_math) = (ox, -oy)` rotated by `pad.rotation_mdeg`, yielding world copper center `copper_pos = drill_pos + rotate_ccw(ox, -oy, rotation_mdeg)`.

### 4.3 Copper Graphics (`gr_*` / `fp_*` on `*.Cu`)

- **KiCad primitive types on copper layers (`F.Cu`, `B.Cu`, `In*.Cu`):**
  - Board-level: `gr_line`, `gr_rect`, `gr_circle`, `gr_arc`, `gr_poly`, `gr_curve` (cubic Bézier), `gr_text`, `gr_textbox`.
  - Footprint-level (in footprint-local coordinates transformed by `transform_fp_point`): `fp_line`, `fp_rect`, `fp_circle`, `fp_arc`, `fp_poly`, `fp_curve`, `fp_text`, `fp_textbox`.
  - Shapes (`rect`, `circle`, `poly`) carry `(stroke (width W) ...)` and `(fill solid|yes|none|no)`. Open shapes (`line`, `arc`, `curve`) are stroked paths of width `W`.
- **Net assignment & DRC/pour obstacle semantics (verified in `D3_copper_graphics_drc`):**
  - Graphic copper items carry **no net** (`<no net>` / net 0) — they cannot be assigned a `(net ...)` in `.kicad_pcb`. (Only zones, segments, arcs, vias, and pads carry nets.)
  - **Every** graphic primitive on `*.Cu` (`gr_line`, `gr_rect`, `gr_circle`, `gr_arc`, `gr_poly`, `gr_text`, and `fp_line`) is a **live foreign copper obstacle** in KiCad 10 DRC:
    - `D3` produced **6 violations** (all 6 primitives): `clearance` (`0.20 mm` required) for `gr_line`, `gr_rect`, `gr_circle`, `gr_poly`, `fp_line`, and `shorting_items (nets <no net> and NET_A)` for `gr_text` overlapping a track.
    - Filled zones also clear around copper graphics by `max(zone.clearance, net_clearance)`.
- **Current `pcb-io` state:** [`collect_graphic_edge_cuts_slice`](../../crates/pcb-io/src/kicad/geometry.rs#L94-L202) filters strictly for `(layer "Edge.Cuts")` and ignores all `gr_*`/`fp_*` on `*.Cu` without warning.

### 4.4 `(remove_unused_layers yes|no)` and `(keep_end_layers yes|no)`

- **KiCad 9/10 `.kicad_pcb` encoding:**
  - On THT pads and vias: `(remove_unused_layers yes|no)` and `(keep_end_layers yes|no)`.
  - In repo fixtures (e.g. [`hi_hat.kicad_pcb`](../../fixtures/kicad/hi_hat.kicad_pcb), [`envelope_follower.kicad_pcb`](../../fixtures/kicad/envelope_follower.kicad_pcb)), pads explicitly emit `(remove_unused_layers no)`.
  - When KiCad 10 saves a pad or via with `(remove_unused_layers yes)`, it emits:
    ```lisp
    (remove_unused_layers yes)
    (keep_end_layers no)          ; or yes (keeps F.Cu/B.Cu outer rings)
    (zone_layer_connections ...)  ; layers where zones connect
    ```
- **Empirical KiCad 10.0.1 behavior (`D4_anchored`):**
  - On a 4-layer board (`F.Cu`, `In1.Cu`, `In2.Cu`, `B.Cu`):
    - THT pad (`size 2.0`, `drill 1.0`) and via (`size 1.0`, `drill 0.3`) with `(remove_unused_layers no)` (or omitted) **shorted** (`shorting_items`) against a `NET_B` track on `In1.Cu` passing through the annular ring (`x = 20.86` / `20.51`).
    - Identical THT pad and via with `(remove_unused_layers yes)` **passed cleanly** (`0 violations`) because the unconnected `In1.Cu` annular ring is stripped, leaving only the drilled barrel governed by `min_hole_clearance` (`0.26 mm >= 0.25 mm`).
- **Alignment with post-`#259` unflashed THT barrel semantics:**
  - `pcb-core`, `pcb-drc`, and `pcb-pour` **already model unflashed THT layers** via `Pad::layers` (`LayerSet`) + `Pad::drill` (`Some(d)`): on layers absent from `pad.layers`, `pcb-drc` measures foreign clearance from `pad.drill / 2`, `pcb-pour` cuts/floods the drill barrel, and `pcb-core::seed` requires a flashed layer for `Pad <-> Via` contact (see [`crates/pcb-drc/src/README.md#L24`](../../crates/pcb-drc/src/README.md#L24)).
  - Therefore, for THT pads with `(remove_unused_layers yes)` and `(keep_end_layers yes)`, stripping unconnected inner layers from `Pad::layers` (retaining `F.Cu`/`B.Cu` plus any inner layer that has a connected fixed track or same-net zone) maps **directly** onto the existing post-`#259` unflashed THT model!
  - Note: For **vias**, `Via` currently assumes flashed copper on every spanned layer (`start_layer..=end_layer`); supporting `(remove_unused_layers yes)` on vias would additionally need a per-via flag or flashed-layer mask.

### 4.5 `(via micro ...)` and Microvia Rules

- **KiCad `.kicad_pcb` & `.kicad_pro` encoding:**
  - `.kicad_pcb`: `(via micro (at x y) (size D) (drill d) (layers "F.Cu" "In1.Cu") (net ...))` (adjacent outer-to-inner or stacked adjacent layer pair).
  - `.kicad_pro`: `board.design_settings.rules` defines `min_microvia_diameter` (`0.2 mm` in fixtures), `min_microvia_drill` (`0.1 mm`), and `allow_microvias` (bool); `net_settings.classes[]` defines `microvia_diameter` (`0.3 mm` in `Default`, `null` in named classes) and `microvia_drill` (`0.1 mm`).
- **Empirical KiCad 10.0.1 DRC checks (`D5_microvia_rules`, `D5b`, `D5c`):**
  - Drill checked against `min_microvia_drill` → `microvia_drill_out_of_range` (`0.08 mm < 0.10 mm`).
  - Annular ring checked against `min_via_annular_width` (`(size - drill) / 2 >= min_via_annular_width`) → `annular_width`.
  - **Empirical quirk observed in `kicad-cli 10.0.1` (`D5b` vs `D5c`):** `via_diameter` on `(via micro ...)` reported `board setup constraints min diameter` equal to `Default` netclass `microvia_diameter` (`0.30 mm` in `D5`, `0.35 mm` in `D5b`), whereas raising `min_microvia_diameter` to `0.40 mm` above `Default.microvia_diameter: 0.30 mm` did not trigger on a `0.35 mm` microvia in `D5c`. For `pcb-drc`, treating `min_microvia_diameter` as the hard DRC floor for microvias (distinct from `min_via_diameter` for standard/blind/buried vias) is the clean, documented intent of `.kicad_pro`.
- **Current `pcb-io` state:** [`crates/pcb-io/src/kicad.rs#L434-L450`](../../crates/pcb-io/src/kicad.rs#L434-L450) parses `(via ...)` without inspecting the optional `blind` / `micro` type atom at index 1, so microvias are treated as blind vias and checked against `min_via_diameter` / `min_via_drill` (causing false `ViaGeometry` errors on valid microvias).

### 4.6 `Custom` and `Trapezoid` Pads

- **KiCad 6–10 `.kicad_pcb` syntax:**
  - `trapezoid`: `(pad "1" smd trapezoid (at ...) (size W H) (rect_delta dx dy) ...)` — one of `dx`/`dy` is non-zero, tapering the opposite edges by `±delta/2`.
  - `custom`: `(pad "1" smd custom (at ...) (size W H) (options (clearance outline|convexhull) (anchor rect|circle)) (primitives (gr_poly ...) (gr_line ...) (gr_circle ...) (gr_arc ...) (gr_rect ...)))` — anchor pad (`size W H`) unioned with pad-local graphic primitives; `(clearance convexhull)` checks clearance against the convex hull, `(clearance outline)` against the exact primitive union.
- **Current `pcb-io` state:** [`elements.rs#L622-L633`](../../crates/pcb-io/src/kicad/elements.rs#L622-L633) approximates both as `PadShape::Rect { width, height }` (emitting a non-fatal warning up to `MAX_PAD_WARNINGS = 16`). For `custom` pads, `(size W H)` is only the **anchor** size, NOT the bounding box of `(primitives ...)`, so the current rect approximation can **under-approximate** large L-shaped/polygonal custom pads (e.g., RF/shield pads or thermal paddles with cutouts).

---

## 5. Starved Thermal Relief Verification (`min_resolved_spokes` / `starved_thermal`)

### 5.1 `.kicad_pro` Encoding & Fixture Defaults

All 9 KiCad 10 `.kicad_pro` fixtures set ([`combined_unit.kicad_pro#L105`](../../fixtures/kicad/combined_unit.kicad_pro#L105), [`#L135`](../../fixtures/kicad/combined_unit.kicad_pro#L135)):
- `board.design_settings.rule_severities.starved_thermal = "error"`
- `board.design_settings.rules.min_resolved_spokes = 2` (can also be overridden per-zone via `(min_resolved_spokes N)` or custom rules).

### 5.2 Empirical KiCad 10.0.1 Definition of a "Resolved Spoke"

Verified via `E1_starved_thermal`, `E2_starved_thermal_rect_and_pinched`, and `E3_spoke_width_sweep` with `kicad-cli 10.0.1 --refill-zones`:

1. **Candidate spoke geometry & angle:**
   - KiCad generates up to **4 candidate thermal relief spokes** per thermal-connected pad:
     - Default angle: **0° / 90° / 180° / 270°** (pad-local axes) for `rect` / `roundrect` / `oval` pads; **45° / 135° / 225° / 315°** for `circle` pads (overridable via `(thermal_bridge_angle <deg>)` on pad/footprint/zone).
     - Notice in `E1`: a circular pad surrounded on 3 orthogonal sides (`-X`, `+X`, `-Y`) still passed with `>= 2` spokes because KiCad placed its 45° diagonal spokes through the open corners!
   - Spoke width is `max(zone.thermal_bridge_width, zone.min_thickness)` (or pad-level `thermal_bridge_width` if set).
2. **Resolved spoke criteria:**
   - A candidate spoke is counted as **resolved** iff, after subtracting foreign clearances/keepouts/board-edge and applying the zone's `min_thickness` opening, the spoke **actually bridges** continuously from the pad copper to the filled zone copper without being severed by `min_thickness` or foreign clearances.
   - Verified in `E2` & `E3` (`min_thickness = 0.25 mm`, `thermal_bridge_width = 0.50 mm`, `zone.clearance = 0.30 mm`):
     - `T_1spoke` (3 sides blocked) → `starved_thermal: Thermal relief connection to zone incomplete (layer F.Cu; zone min spoke count 2; actual 1)`.
     - `E3` pinch sweep on the 2nd spoke between two rounded foreign track tips:
       - Clear opening `0.10 mm` → **FAIL (`actual 1 < 2`)**
       - Clear opening `0.20 mm` → **FAIL (`actual 1 < 2`)**
       - Clear opening `0.24 mm` → **PASS (`actual >= 2`)** (at the point pinch between round caps, the opening widens immediately off-centerline so the spoke survives `min_thickness = 0.25 mm` erosion and bridges into the zone).
   - Pads with `PadConnection::Solid` or `PadConnection::None` (or SMD pads under `ThruHoleOnly`) are not subject to `starved_thermal`.

### 5.3 How `pcb-pour` Currently Generates Thermal Spokes

In [`crates/pcb-pour/src/geom/offset.rs#L193-L255`](../../crates/pcb-pour/src/geom/offset.rs#L193-L255) (`thermal_spokes_for_pad`) and [`crates/pcb-pour/src/filler.rs#L761-L885`](../../crates/pcb-pour/src/filler.rs#L761-L885):

1. `filler.rs` cuts thermal-relief air-gap voids (`circumscribed_pad_halo(pad, group.thermal_gap)` ∪ `drill + thermal_gap`) out of `legal_region`, then runs `morphological_opening(&main_pour, group.min_thickness)` **before** unioning spokes (ADR-0006).
2. `thermal_spokes_for_pad` constructs **4 pad-axis rectangles** (`+X`, `-X`, `+Y`, `-Y` rotated by `pad.rotation_mdeg`; always 0°/90°, not 45° for circles) of width `spoke_w = thermal_bridge_width.max(min_thickness)`.
3. For each of the 4 `raw_spokes` ([`filler.rs#L835-L882`](../../crates/pcb-pour/src/filler.rs#L835-L882)):
   - Clips the spoke against `nearby_legal` (`intersect_shapes(&spoke_shapes, &nearby_legal)`).
   - Checks each clipped piece touches both `pad_core` (`!intersect_shapes(&single, core).is_empty()`) AND `nearby_pour` (`!intersect_shapes(&single, &nearby_pour).is_empty()`).
   - If so, appends `single` to `valid_spoke_shapes` and unions all valid spokes into `main_pour`.
4. **Two key observations for `#318`:**
   - **Spoke counting is nearly free in `pcb-pour`:** `filler.rs` already iterates per-pad over the 4 candidate spokes and tests each spoke for simultaneous contact with `pad_core` and `main_pour`! Counting how many of the 4 spokes produced a valid bridging piece gives the exact resolved-spoke count during pour — **with one caveat:** `filler.rs` currently does **not** run `morphological_opening(..., min_thickness)` (or a minimum-width check) on the clipped spoke piece itself, so a hair-thin 10 nm sliver left after `spoke ∩ legal_region` would currently be accepted as a valid spoke! Adding a `min_thickness` opening (or erosion check) on clipped spoke pieces closes both a sliver-generation bug and makes spoke resolution match KiCad 10's `E3` behavior.
   - **In `pcb-drc` (independent of `pcb-pour`):** For already-filled `FilledZone` polygons (e.g., imported from KiCad or produced by any pour engine), `pcb-drc` can verify `starved_thermal` by intersecting the filled zone polygon with a thin annular ring around the pad's thermal air gap (at radius `pad_edge + thermal_gap / 2`) and counting distinct connected arc/polygon components whose cross-sectional width meets `min_thickness` (or checking `>= min_resolved_spokes` distinct bridging spokes).

---

## Summary of Actionable Inputs for Downstream Decision Tickets

- **For `#316` (Hole clearances, per-netclass vias, local clearances):**
  - Add `min_hole_clearance` (foreign drill-edge-to-copper-edge across NPTH/PTH/via) and `min_hole_to_hole` (all overlapping-span hole pairs, both same-net and diff-net; disjoint blind/buried spans exempt; coordinate with `DrillOverlap` to avoid double-reporting).
  - Add `Net::via_diameter` / `Net::via_drill` as **Routing Targets** (board `min_via_*` remains the DRC Floor), with touchpoints mapped across all 6 crates.
  - Add `Pad::clearance: Option<Nm>` (flattened pad > footprint); decide between KiCad's exact tier-override (`local` overrides foreign netclass down to `min_clearance`) vs. conservative `max(local, netclass)`.
- **For `#317` (Tiered KiCad geometry fidelity):**
  - `(drill oval a b)` maps directly to existing `PadCore::Capsule` rotated by `pad.rotation_mdeg`.
  - `(drill ... (offset ox oy))` shifts copper by `(+ox, -oy)` in `pcb-core` math-local coordinates around the drill center at `pad.position`.
  - `gr_*`/`fp_*` on `*.Cu` are netless foreign copper obstacles in KiCad DRC & pour.
  - `(remove_unused_layers yes)` on THT pads aligns directly with post-`#259` unflashed THT `LayerSet` semantics.
  - `(via micro ...)` needs a `ViaKind`/flag so `pcb-drc` validates it against `min_microvia_diameter`/`min_microvia_drill` instead of `min_via_diameter`/`min_via_drill`.
  - `custom` pads' `(size W H)` is only the anchor, not the primitive bbox — needs primitive-bbox or polygon fidelity.
- **For `#318` (Starved thermal relief verification):**
  - KiCad 10 `min_resolved_spokes` (default `2`, severity `error`) counts distinct candidate spokes that bridge pad-to-pour after clearance knockout and `min_thickness` opening.
  - `pcb-pour/src/filler.rs` already tests all 4 spokes individually; adding `min_thickness` filtering on clipped spoke pieces + a `pcb-drc` ring-crossing spoke counter gives full parity.
