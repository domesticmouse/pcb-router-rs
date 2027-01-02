# Research: Why `micropetal_uno_r3` Currently Fails Baseline DRC in `grid-pathfinder` and `shape-pathfinder`

- **Ticket:** [#431](https://github.com/domesticmouse/pcb-router-rs/issues/431) (under map [#429](https://github.com/domesticmouse/pcb-router-rs/issues/429), feeding decision ticket [#435](https://github.com/domesticmouse/pcb-router-rs/issues/435))
- **Context:** [`fixtures/kicad/micropetal_uno_r3.kicad_pcb`](../../fixtures/kicad/micropetal_uno_r3.kicad_pcb) was added as a KiCad 10 USB differential-pair fixture with `expect_pass: false` in [`fixtures/kicad/manifest.json`](../../fixtures/kicad/manifest.json). While the KiCad reference routing passes `pcb-drc` cleanly (`0` errors), `pcb-bench` currently reports `31` DRC errors for `grid-pathfinder` and `26` DRC errors + `9.66 mm` close parallel run for `shape-pathfinder`.
- **Primary sources inspected:**
  - [`fixtures/kicad/micropetal_uno_r3.kicad_pcb`](../../fixtures/kicad/micropetal_uno_r3.kicad_pcb), [`fixtures/kicad/micropetal_uno_r3.kicad_pro`](../../fixtures/kicad/micropetal_uno_r3.kicad_pro), [`fixtures/kicad/manifest.json`](../../fixtures/kicad/manifest.json)
  - [`crates/pcb-router-grid/src/lib.rs`](../../crates/pcb-router-grid/src/lib.rs), [`crates/pcb-router-grid/src/grid.rs`](../../crates/pcb-router-grid/src/grid.rs)
  - [`crates/pcb-router-shape/src/engine.rs`](../../crates/pcb-router-shape/src/engine.rs), [`crates/pcb-router-shape/src/rails.rs`](../../crates/pcb-router-shape/src/rails.rs), [`crates/pcb-router-shape/src/post_opt.rs`](../../crates/pcb-router-shape/src/post_opt.rs)
  - [`crates/pcb-drc/src/emc_metrics.rs`](../../crates/pcb-drc/src/emc_metrics.rs)
  - Empirical runs of `pcb-bench` (`--fixture micropetal_uno_r3`), full DRC dumps for raw and poured `GridRouter` / `ShapeRouter`, pitch/iteration sensitivity sweeps, and local `/opt/homebrew/bin/kicad-cli` (`10.0.9`) `pcb drc --format json` on commit `b965ad4`.

---

## Executive Summary

1. **Neither USB-C (`J2`) nor ESD (`U5`) causes a single DRC error in either router.** Every single baseline DRC error in `grid-pathfinder` (`31/31`) and `25/26` errors in `shape-pathfinder` (plus the 26th on `/PA12`↔`/PA13` exiting `U1.33`/`U1.34`) occurs on **`F.Cu` (`L0`) around MCU `U1` (`PY32F071C1xU6`, `QFN-48-1EP_6x6mm_P0.4mm_EP4.4x4.4mm`)**, where 48 pads sit on a **`0.400 mm` pitch** (`0.200 mm` pad width, `0.200 mm` pad-to-pad gap).
2. **`grid-pathfinder` (`31` DRC errors) fails strictly due to `0.250 mm` grid-pitch quantization vs. `U1`'s `0.400 mm` pitch:**
   - Default netclass rules in [`.kicad_pro`](../../fixtures/kicad/micropetal_uno_r3.kicad_pro) require `trace_width = 0.180 mm` and `clearance = 0.127 mm`, so two parallel tracks require `0.307 mm` center-to-center.
   - At `GridConfig::default().pitch = 0.250 mm`, `1` grid pitch yields `0.070 mm < 0.127 mm` (illegal), forcing `2` grid pitches (`0.500 mm > 0.400 mm` QFN pitch). Twelve adjacent `0.400 mm` pins (`4.40 mm` span) cannot escape onto `0.500 mm`-spaced grid lanes (`5.50 mm` needed), so PathFinder fails to converge within `max_iterations = 40` and emits its lowest-conflict snapshot with `26` track-to-track (`0.070 mm`), `3` track-to-via, and `2` `HoleClearance` errors.
   - **Empirical proof:** Dropping `GridConfig::pitch` to **`0.125 mm`** (`3` pitches = `0.375 mm`, satisfying `0.307 mm <= 0.375 mm <= 0.400 mm`) converges in `34` iterations with **`0` DRC errors**, **`0.000 mm` close parallel run**, and finishes **28% faster** (`13.19 s` vs. `18.30 s`).
3. **`shape-pathfinder` (`26` DRC errors + `9.657 mm` close parallel run) is structurally deadlocked at `U1` — not merely iteration-limited:**
   - Doubling `ShapeConfig::max_iterations` from `40` to `80` produces the **exact same** `26` DRC errors (`28` conflicts) and `9.657 mm` close parallel run (in `46.55 s` vs. `14.93 s`).
   - `EscapeRails` ([`crates/pcb-router-shape/src/rails.rs`](../../crates/pcb-router-shape/src/rails.rs)) emits pad-center rails on `U1`'s `0.400 mm` pitch, and `ShapeRouter` drops `0.600 mm` vias directly onto those rails (`via_r + track_hw + clr = 0.300 + 0.090 + 0.127 = 0.517 mm > 0.400 mm`), colliding with both neighboring `0.400 mm` rails (`actual = 0.010 mm` edge clearance) while adjacent signals converge onto the same `2.0 mm` Steiner lattice vertices (`(38.0, 24.0)`, `(28.0, 26.0)`).
   - The `9.657 mm` close parallel run (`XT-001`) is `/PB12 <-> /PB9` on `B.Cu` (`L1`, `5.657 mm + 4.000 mm` at `0.127 mm` edge clearance). Because [`crates/pcb-router-shape/src/post_opt.rs`](../../crates/pcb-router-shape/src/post_opt.rs) skips nets with residual dynamic conflicts during `SpreadPass`, `/PB9` (conflicting with `/PB8` at `U1.45`/`U1.46`) is skipped and never spread away from `/PB12`.
4. **Reference board DRC parity (`kicad-cli` vs. `pcb-drc`):**
   - `kicad-cli 10.0.9` reports **`0` errors**, **`0` unconnected items**, and **`0` copper/clearance/hole/edge/width warnings** on the reference `.kicad_pcb` (both default and `--all-track-errors --severity-all`); its only `70` entries are `lib_footprint_issues` warnings from missing local symbol/footprint library tables.
   - `pcb-drc` likewise reports **`0` errors** and `0.000 mm` close parallel run (plus `107` advisory EMC warnings: `105` `ReferencePlaneVoid` + `2` `ReferencePlaneSplitCrossing`).
   - Importantly, the human-routed reference board achieves clean `U1` fanout by routing **`552` segments at `0.160 mm`** (below the `.kicad_pro` `0.180 mm` Default target, above the `0.127 mm` DRC floor) and placing **`251` `0.55 / 0.25 mm` vias + `10` `0.45 / 0.20 mm` vias** (smaller than the `.kicad_pro` `0.60 / 0.30 mm` Default via).
5. **USB 2.0 Full-Speed differential-pair topology:**
   - The USB pair spans two net pairs separated by `47 Ω` series termination resistors (`R17`/`R16`):
     - **Connector-to-resistor (`F.Cu`, `0` vias):** `Net-(U5-IO1)` (`D+`, `28.321 mm` total including `J2.A6↔B6` rear bridge + `R1` `1.5 kΩ` pull-up stub) and `Net-(U5-IO2)` (`D-`, `24.185 mm` total including `J2.A7↔B7` front bridge), passing through `U5` (`SRV05-4`) and `D5` (`BAT54C`) at `0.250 mm` width and `1.650 mm` edge-to-edge gap (mostly uncoupled pass-through routing).
     - **Resistor-to-MCU (`F.Cu`, `0` vias):** `/PA12` (`D+`, `R17.2 → U1.33`, `10.359 mm`, `w = 0.220 mm`) and `/PA11` (`D-`, `R16.2 → U1.32`, `12.865 mm`, `w = 0.220 mm`, skew `2.506 mm`), coupled for `4.675 mm` exiting `U1` at `0.400 mm` center-to-center (`0.180 mm` gap).
   - [`.kicad_pro`](../../fixtures/kicad/micropetal_uno_r3.kicad_pro) defines `Default` diff-pair rules (`diff_pair_width = 0.20 mm`, `diff_pair_gap = 0.25 mm`, `diff_pair_via_gap = 0.25 mm`) but `diff_pair_dimensions: []` and no custom netclasses; `pcb-io` does not yet parse `diff_pair_*` fields.

---

## 1. Board & Rules Baseline

From [`fixtures/kicad/micropetal_uno_r3.kicad_pcb`](../../fixtures/kicad/micropetal_uno_r3.kicad_pcb) (`version 20260206`, `generator_version "10.0"`) and [`fixtures/kicad/micropetal_uno_r3.kicad_pro`](../../fixtures/kicad/micropetal_uno_r3.kicad_pro):

- **Board geometry:** 2-layer (`F.Cu`, `B.Cu`), `68.834 × 53.594 mm` (`Edge.Cuts` `x ∈ [100.000, 168.834]`, `y ∈ [50.000, 103.594]`), `1.6 mm` FR4, `70` footprints, `261` pads, `56` routable nets (`66` total net entries including unconnected pads), `3` copper zones (`GND` on `F.Cu` and `B.Cu`, `/LDO_5V` on `F.Cu`, each with `clearance = 0.20 mm`, `min_thickness = 0.15 mm`).
- **Local clearance overrides:** **None.** Zero footprints and zero pads carry a local `(clearance ...)` override in `.kicad_pcb`.

### Design Rules (`.kicad_pro`) vs. Actual Reference Board Geometry

| Parameter | `.kicad_pro` Default Netclass (Router Target) | `.kicad_pro` Board Rule (DRC Floor) | Reference `.kicad_pcb` Actual Usage |
|---|---:|---:|---|
| Trace width | `0.180 mm` | `0.127 mm` (`min_track_width`) | `0.16 mm` (552 segs), `0.25 mm` (193), `0.60 mm` (59), `0.20 mm` (16), `0.22 mm` (5), `0.18 mm` (2), `0.32 mm` (2) |
| Clearance | `0.127 mm` | `0.000 mm` (`min_clearance`) | `>= 0.127 mm` everywhere |
| Via diameter / drill | `0.600 / 0.300 mm` | `0.450 / 0.200 mm` (`min_via_annular_width = 0.125 mm`) | `0.55 / 0.25 mm` (251 vias), `0.45 / 0.20 mm` (10 vias; 4 at `U1`), `0.70 / 0.35 mm` (1 via) |
| Hole clearance / H2H | — | `0.150 mm` / `0.250 mm` | Clean |
| Edge clearance | — | `0.400 mm` | Clean |
| Diff-pair width / gap | `0.200 mm` / `0.250 mm` (`via_gap = 0.250 mm`) | — (`diff_pair_dimensions: []`) | `0.22 mm` (`/PA11`/`/PA12`), `0.20–0.25 mm` (`Net-(U5-IO1/2)`) |

### Fine-Pitch Footprints on `micropetal_uno_r3`

| Ref | Value | Footprint | Pads | Min Diff-Net Pitch (c2c) | Pad Size (mm) | Pad Edge Gap | Router DRC Errors (Grid / Shape) |
|---|---|---|---:|---:|---|---:|---:|
| **`U1`** | `PY32F071C1xU6` | `QFN-48-1EP_6x6mm_P0.4mm_EP4.4x4.4mm` | 58 | **`0.400 mm`** | `0.85 × 0.20` | `0.200 mm` | **31 / 25** (+1 `/PA12`↔`/PA13` near `R17.2`) |
| `J2` | `USB2.0_16P` | `USB_C_Receptacle_HCTL_HC-TYPE-C-16P-01A` | 22 | `0.500 mm` | `0.30 × 1.30` | `0.200 mm` | `0 / 0` |
| `U7` | `TPS2116DRLR` | `SOT-583-8` | 8 | `0.500 mm` | `0.67 × 0.30` | `0.200 mm` | `0 / 0` |
| `U5` | `SRV05-4` | `SOT-23-6` | 6 | `0.950 mm` | `1.325 × 0.60` | `0.350 mm` | `0 / 0` |
| `U2` | `MIC5504-3.3YM5` | `SOT-23-5` | 5 | `0.950 mm` | `1.325 × 0.60` | `0.350 mm` | `0 / 0` |
| `C*`/`R*` | 0402 passives | `C_0402` / `R_0402` | 2 | `0.960–1.020 mm` | `0.56 × 0.62` | `0.400 mm` | `0 / 0` |

Note the critical geometric inequality at `U1` under the `.kicad_pro` Default netclass (`w = 0.180 mm`, `clr = 0.127 mm`, `via = 0.600 / 0.300 mm`):
- **Track-to-track required c2c:** `0.180 + 0.127 = 0.307 mm` (`<= 0.400 mm` QFN pitch — continuous-space parallel escape is feasible with `0.093 mm` margin).
- **Track-to-via required c2c:** `0.300 + 0.090 + 0.127 = 0.517 mm` (`> 0.400 mm` QFN pitch — **impossible** to place a `0.600 mm` via on a `0.400 mm` pad axis without violating both adjacent `0.400 mm` escape lanes; edge clearance is `0.400 - 0.300 - 0.090 = 0.010 mm`).
- **Track-to-via hole clearance required c2c:** `0.150 (drill_r) + 0.090 (track_hw) + 0.150 (hole_clr) = 0.390 mm` (`<= 0.400 mm`, leaving only `0.010 mm` margin).

---

## 2. `kicad-cli pcb drc` Baseline & `pcb-drc` Parity

Running local `/opt/homebrew/bin/kicad-cli` (`10.0.9`) on [`fixtures/kicad/micropetal_uno_r3.kicad_pcb`](../../fixtures/kicad/micropetal_uno_r3.kicad_pcb):

```text
kicad-cli pcb drc --format json --output /tmp/micropetal_ref_drc.json fixtures/kicad/micropetal_uno_r3.kicad_pcb
kicad-cli pcb drc --all-track-errors --severity-all --format json --output /tmp/micropetal_ref_drc_all.json fixtures/kicad/micropetal_uno_r3.kicad_pcb
```

| Checker | Hard Errors | Unconnected | Warnings | Breakdown |
|---|---:|---:|---:|---|
| `kicad-cli 10.0.9` (default & `--all-track-errors --severity-all`) | **`0`** | **`0`** | `70` | `70 × lib_footprint_issues` (missing local KiCad footprint library table entries in headless environment); `0` copper, clearance, hole, edge, width, annular, courtyard, or silk findings |
| `pcb-drc` (via `pcb-bench` reference check) | **`0`** | **`0`** | `107` | `105 × ReferencePlaneVoid` + `2 × ReferencePlaneSplitCrossing`; `close_parallel_run_mm = 0.000 mm`; `under_target_track_count = 552` (`1400.964 mm` at `0.16 mm` vs `0.18 mm` target) |

**Parity conclusion:** Both `kicad-cli` and `pcb-drc` agree that the reference `.kicad_pcb` has **`0` hard DRC errors** and **`0` unconnected items**, with no special pad/footprint clearance overrides or hidden KiCad exclusions (`drc_exclusions: []` in `.kicad_pro`).

---

## 3. Root Cause of `grid-pathfinder` Baseline Failures (`31` DRC Errors)

### 3.1 Full Error Categorization (Poured Run, `pcb-bench` Default)

`grid-pathfinder` (`GridConfig::default()`, `pitch = 0.250 mm`, `max_iterations = 40`) fails to converge (`iterations = 43` including 3 pour recovery iterations; `43.8M` pops, `1012` ripups, `18.30 s`) and emits `31` `Severity::Error` violations (`34` before pour). **100% (`31/31`) are on `F.Cu` (`L0`) at `U1` (`QFN-48`, `P0.4mm`):**

| Category | Count | Measured vs. Required | Exact Failing Net Pairs (all at `U1` on `F.Cu`) |
|---|---:|---|---|
| **Track-to-Track Clearance** | **26** | **`0.070 mm < 0.127 mm`** (all 26!) | `/PF8_BOOT0`↔`/PB7` (2), `/PA12`↔`/PA13` (2), `Net-(U1-PF1)`↔`/RST` (4), `Net-(U1-PC14)`↔`Net-(U1-PC15)` (4), `/PB15`↔`/PA8` (3), `/PB9`↔`/PB8` (2), `/PA7`↔`/PB0` (2), `/PA6`↔`/PA5` (1), `/PB5`↔`/PB4` (4), `/I2C1_SCL`↔`/PB2` (2) |
| **Track-to-Via Clearance** | **3** | `-0.140 mm` (×2), `0.110 mm` (×1) `< 0.127 mm` | `/PF8_BOOT0`↔`via#48(/PB7)` (`-0.140 mm`), `/PA7`↔`via#80(/PB0)` (`-0.140 mm`), `/PB6`↔`via#48(/PB7)` (`0.110 mm`) |
| **Track-to-Via HoleClearance** | **2** | **`0.010 mm < 0.150 mm`** (×2) | `/PF8_BOOT0`↔`via#48(/PB7)` (`0.010 mm`), `/PA7`↔`via#80(/PB0)` (`0.010 mm`) |
| **Total** | **31** | — | **100% adjacent `0.40 mm` pins around all 4 sides of `U1`** |

### 3.2 Exact Mechanism: Grid-Pitch Quantization Pigeonhole

Every single measured clearance is an exact multiple of the `0.250 mm` grid pitch ([`crates/pcb-router-grid/src/lib.rs`](../../crates/pcb-router-grid/src/lib.rs), [`crates/pcb-router-grid/src/grid.rs`](../../crates/pcb-router-grid/src/grid.rs)):
- **Adjacent grid lines (1 pitch = `0.250 mm`):**
  - Track-to-track edge clearance: `0.250 - 0.180 = 0.070 mm < 0.127 mm` (all 26 track-to-track errors).
  - Track-to-via copper clearance: `0.250 - 0.300 - 0.090 = -0.140 mm` (2 errors).
  - Track-to-via hole clearance: `0.250 - 0.150 - 0.090 = 0.010 mm < 0.150 mm` (2 errors).
- **2 grid pitches (`0.500 mm`):**
  - Track-to-track is legal (`0.500 - 0.180 = 0.320 mm >= 0.127 mm`), **but `0.500 mm > 0.400 mm` QFN pin pitch**, so 12 adjacent pins along a `4.40 mm` side of `U1` cannot fit onto 12 legal grid lines (`11 × 0.500 = 5.50 mm`).
  - Track-to-via is *still* illegal at 2 pitches: `0.500 - 0.300 - 0.090 = 0.110 mm < 0.127 mm` (1 error: `/PB6`↔`via#48(/PB7)`), forcing 3 pitches (`0.750 mm`) around every `0.600 mm` via.

Because `GridEngine`'s disk halo (`build_disk_halo` in [`crates/pcb-router-grid/src/grid.rs`](../../crates/pcb-router-grid/src/grid.rs)) accurately flags these overlaps as congestion, PathFinder detects the conflicts but cannot escape the pigeonhole around `U1`, thrashes to `max_iterations = 40`, and emits its lowest-conflict snapshot.

### 3.3 Empirical Verification (Grid Pitch Sweep)

| `GridConfig::pitch` | Min Legal Track Spacing | Fits `0.400 mm` QFN Pitch? | DRC Errors | Close Parallel | Iterations | Elapsed |
|---:|---:|:---:|---:|---:|---:|---:|
| `0.250 mm` (default) | `2 × 0.250 = 0.500 mm` | No | `31` | `0.000 mm` | `43` (capped) | `18.30 s` |
| `0.200 mm` | `2 × 0.200 = 0.400 mm` | Tight (0 mm alignment slack) | `7` | `0.000 mm` | `50` | `14.20 s` |
| **`0.125 mm`** | **`3 × 0.125 = 0.375 mm`** | **Yes (`0.025 mm` slack)** | **`0` (PASS)** | **`0.000 mm`** | **`34` (converged)** | **`13.19 s`** |

---

## 4. Root Cause of `shape-pathfinder` Baseline Failures (`26` DRC Errors + `9.657 mm` Close Parallel Run)

### 4.1 Full Error Categorization (Poured Run, `pcb-bench` Default)

`shape-pathfinder` (`ShapeConfig::default()`, `steiner_pitch = 2.0 mm`, `local_steiner_pitch = 0.5 mm`, `max_iterations = 40`) terminates at `iters = 40` with `conflicts = 28` (`1336` ripups, `14.93 s`), emitting `26` `Severity::Error` violations (`33` before pour). **`25/26` are directly at `U1` (`QFN-48`) on `F.Cu`, and the remaining `1/26` is `/PA12`↔`/PA13` (adjacent `U1.33`/`U1.34` nets) crossing near `R17.2`:**

| Category | Count | Measured vs. Required | Exact Failing Net Pairs (all on `F.Cu`) |
|---|---:|---|---|
| **Track-to-Track Clearance** | **9** | `-0.180 mm` (×7 crossings), `-0.057 mm` (×2) `< 0.127 mm` | `/PA12`↔`/PA13` near `R17.2` (1), `/PA6`↔`/PA7` at `x=28.0` (2), `/PB5`↔`/PB6` at `(38.0, 24.0..24.6)` (5), `/PB8`↔`/PB9` at `U1.45/46` (1) |
| **Track-to-Via Clearance** | **14** | `-0.267 mm` to `0.097 mm < 0.127 mm` (5× at exact **`0.010 mm`**) | `/I2C1_SCL`↔`via#114(/PB2)` (`0.010 mm`), `/PB1`↔`via#114(/PB2)` (`0.093 mm`), `/PA6`↔`via#107(/PA7)` (3×: `-0.267/-0.267/0.010 mm`), `/PA6`↔`via#105(/PA5)` (`-0.073 mm`), `/PB0`↔`via#107(/PA7)` (2×: `0.097/0.093 mm`), `/PB3`↔`via#120(/PB4)` (3×: `0.007/0.007/0.091 mm`), `/PB5`↔`via#120(/PB4)` (`0.010 mm`), `/PB6`↔`via#127(/PB7)` (2×: `0.010/0.010 mm`) |
| **Track-to-Via HoleClearance** | **3** | `-0.117 mm` (×2), `0.077 mm` (×1) `< 0.150 mm` | `/PA6`↔`via#107(/PA7)` (×2), `/PA6`↔`via#105(/PA5)` (×1) |
| **Total** | **26** | — | **25 at `U1` West/East sides + 1 `/PA12`↔`/PA13` crossing** |

### 4.2 Structural Deadlock Proof & Candidate-Graph Mechanism

| `ShapeConfig` Variant | DRC Errors | Residual Conflicts | Close Parallel (`XT-001`) | Elapsed |
|---|---:|---:|---:|---:|
| Default (`max_iterations = 40`, `local_steiner = 500 µm`) | `26` | `28` | `9.657 mm` | `14.93 s` |
| `max_iterations = 80` | **`26` (identical)** | **`28` (identical)** | **`9.657 mm` (identical)** | `46.55 s` |
| `local_steiner_pitch = 250 µm` | `23` | `20` | `0.000 mm` | `16.02 s` |

Doubling the iteration budget produces zero improvement, proving a **candidate-graph structural deadlock** around `U1`:
1. **Pad-axis via placement on `0.400 mm` rails:** [`EscapeRails::build`](../../crates/pcb-router-shape/src/rails.rs) emits horizontal/vertical rails at every pad center (`y = 24.194, 24.594, 24.994, 25.394, ...` on `U1`'s West/East sides). `ShapeRouter` drops `0.600 mm` vias directly onto those pad-center rails (e.g., `via#114(/PB2)` at `(29.750, 24.594)`, `via#120(/PB4)` at `(37.050, 24.194)`, `via#127(/PB7)` at `(38.000, 25.394)`). Because `0.300 + 0.090 + 0.127 = 0.517 mm > 0.400 mm`, every such via violates both adjacent `0.400 mm` escape lanes with exact edge clearance **`0.400 - 0.300 - 0.090 = 0.010 mm`** (`E10, E17, E24, E25, E26`).
2. **Coarse Steiner convergence:** Without staggered fanout dispersal rails outside `U1`, adjacent `0.400 mm` pad rails run straight outward until they meet the coarse `2.0 mm` Steiner lines (`x = 26.0, 28.0, 38.0 mm`), causing multiple nets to collide head-on at the same Steiner vertices (`(38.000, 24.000)` for `/PB5`↔`/PB6`; `(28.000, 26.000)` for `/PA6`↔`/PA7`).

### 4.3 Exact Cause of the `9.657 mm` Close Parallel Run (`XT-001`)

Inspecting [`crates/pcb-drc/src/emc_metrics.rs`](../../crates/pcb-drc/src/emc_metrics.rs) (`compute_close_parallel_run_mm`, threshold `>= 4.0 mm` cumulative same-layer overlap at edge clearance `< 1.25 × 0.127 = 0.15875 mm`) on `shape-pathfinder`'s poured solution reveals a **single offending net pair**:

- **`/PB12 <-> /PB9` on `B.Cu` (`L1`): `9.657 mm` total** (`track#647..track#796`: `5.657 mm` at `0.127 mm` edge clearance + `track#648..track#799`: `4.000 mm` at `0.127 mm` edge clearance).
- **Why `post_opt` trace spreading did not fix it:** [`crates/pcb-router-shape/src/post_opt.rs`](../../crates/pcb-router-shape/src/post_opt.rs) explicitly skips nets with residual dynamic conflicts during Phase A and Phase B (`SpreadPass`). Because `/PB9` carries a residual conflict at `U1.45`/`U1.46` (`E09: /PB8 vs /PB9`), `post_opt` skips `/PB9`, leaving the `/PB12 <-> /PB9` parallel run at exact minimum clearance (`0.127 mm`) and violating the default `max_close_parallel_run_mm: 0.0` budget in [`fixtures/kicad/manifest.json`](../../fixtures/kicad/manifest.json).

---

## 5. USB Differential-Pair Topology & Other Constrained Nets

### 5.1 USB 2.0 Full-Speed Differential Pair (`12 Mbps`)

On `micropetal_uno_r3`, USB `D+` and `D-` are split into **two net pairs** by `47 Ω` series termination resistors (`R17`, `R16`). `R1` (`1.5 kΩ` pull-up to `+3V3` on `Net-(U5-IO1)`) and `D5` (`BAT54C` dual Schottky clamp to `+3V3`) identify `Net-(U5-IO1)` / `/PA12` as **USB D+** and `Net-(U5-IO2)` / `/PA11` as **USB D-**.

#### Segment A: Connector (`J2`) → ESD (`U5`) → Clamp (`D5`) → Series Resistors (`R17`/`R16`)

| Property | `Net-(U5-IO1)` (**USB D+**) | `Net-(U5-IO2)` (**USB D-**) |
|---|---|---|
| Connected pads (ordered J2 → R) | `J2.A6`, `J2.B6`, `U5.6`, `U5.1`, `D5.2`, `R1.1` (1.5k stub), `R17.1` | `J2.A7`, `J2.B7`, `U5.4`, `U5.3`, `D5.1`, `R16.1` |
| Layer / Vias | `F.Cu` only / `0` vias | `F.Cu` only / `0` vias |
| Reference track widths | `0.20 mm` (J2 bridge), `0.25 mm` (main trunk), `0.18 mm` (`R1` stub) | `0.20 mm` (J2 bridge), `0.25 mm` (main trunk) |
| Total copper length (all segments) | `28.321 mm` (13 segments; includes `4.298 mm` `R1` stub + `3.240 mm` `A6↔B6` rear bridge) | `24.185 mm` (11 segments; includes `3.200 mm` `A7↔B7` front bridge) |
| Main-trunk parallel coupling | `14.828 mm` parallel (`y = 85.85` vs `87.75`) at **`1.900 mm` c2c (`1.650 mm` edge gap)** through `U5`/`D5`; `1.100 mm` at `0.500 mm` c2c (`0.275 mm` gap) exiting `J2.B6`/`J2.A7` | Same |

**Critical USB-C (`J2`) pad-interleaving geometry (`x = 161.533 mm`, `0.500 mm` pitch, `0.30 × 1.30 mm` SMD pads):**
- Pad order along `y`: `B6` (`D+`, `86.05`), `A7` (`D-`, `86.55`), `A6` (`D+`, `87.05`), `B7` (`D-`, `87.55`).
- To bridge `A6 ↔ B6` (`D+`) and `A7 ↔ B7` (`D-`) on `F.Cu` with `0` vias, the reference board routes `D+` **behind** the pad row (`x = 162.653 mm`, `w = 0.20 mm`) and `D-` **in front** of the pad row (`x = 160.433 mm`, `w = 0.20 mm`), avoiding any layer transition at `J2`.

#### Segment B: Series Resistors (`R17`/`R16`) → MCU (`U1`, `PY32F071C1xU6`)

| Property | `/PA12` (**USB D+**) | `/PA11` (**USB D-**) | Delta / Skew |
|---|---|---|---|
| Connected pads | `R17.2` `(139.99, 85.60)` ↔ `U1.33` `(134.40, 81.325)` | `R16.2` `(139.99, 88.20)` ↔ `U1.32` `(134.00, 81.325)` | — |
| Layer / Vias | `F.Cu` only / `0` vias | `F.Cu` only / `0` vias | `0` |
| Reference track width | `0.220 mm` (3 segments) | `0.220 mm` (2 segments) | `0.000 mm` |
| Total length | `10.359 mm` | `12.865 mm` | **`2.506 mm` skew** |
| Parallel coupling | `4.675 mm` exiting `U1.32`/`U1.33` at `0.400 mm` c2c (**`0.180 mm` edge gap**), then `4.790 mm` horizontal at `2.200 mm` c2c (`1.980 mm` gap) | Same | — |

Note that on a 2-layer `1.6 mm` FR4 board (`F.Cu` signal over `B.Cu` `GND` pour), true `90 Ω` edge-coupled differential microstrip is impractical with narrow traces, and USB 2.0 Full-Speed (`12 Mbps`, ~10–20 ns rise time) tolerates several millimeters of skew — which is why the reference board uses `0.22–0.25 mm` traces, `0` vias, and `2.506 mm` skew on `/PA11`/`/PA12`.

### 5.2 Other Notable Constrained Nets

| Subsystem | Nets | Pads / Components | Reference Routing | Notable Constraints |
|---|---|---|---|---|
| **24 MHz HSE Crystal** | `Net-(U1-PF0)`, `Net-(U1-PF1)` | `Y1` (`3225-4Pin`), `C4`/`C5` (`18 pF`), `U1.5`/`U1.6` | `F.Cu` only, `0` vias, `9.995 mm` / `14.236 mm`, `w = 0.16–0.20 mm` | Short, same-layer crystal traces; `U1.6` currently fails grid DRC against adjacent `U1.7 (/RST)` |
| **32.768 kHz LSE Crystal** | `Net-(U1-PC14)`, `Net-(U1-PC15)` | `Y2` (`3215-2Pin`), `C7`/`C8` (`15 pF`), `U1.3`/`U1.4` | `15.871 mm` (`F.Cu`, `0` vias) / `15.834 mm` (`F.Cu`/`B.Cu`, `2` vias), `w = 0.16 mm` | Adjacent `U1.3`/`U1.4` pins currently fail grid DRC (`4` errors) |
| **I2C Buses** | `/I2C1_SCL`, `/I2C1_SDA`, `/I2C2_SCL`, `/I2C2_SDA` | `U1.21`/`22`, `U1.26`/`27` → headers | `w = 0.16 mm`, `22.6–79.4 mm`, `0–6` vias | `/I2C1_SCL` fails both grid and shape DRC at `U1.20`/`21` |
| **SWD Debug** | `/PA13`, `/PA14` | `J1` (SWD) ↔ `U1.34`/`U1.37` | `w = 0.16 mm`, `34.7–37.0 mm`, `1–2` vias | `/PA13` (`U1.34`) sits adjacent to USB `/PA12` (`U1.33`) and fails DRC in both routers |
| **USB-C CC** | `Net-(J2-CC1)`, `Net-(J2-CC2)` | `J2.A5`/`B5` ↔ `R2`/`R3` (`5.1 kΩ`) | `w = 0.16 mm`, `7.6–10.6 mm`, `0–2` vias | `0` DRC errors in both routers |
| **Power Rails** | `VBUS`, `/VBUS_FUSED`, `/VIN`, `/LDO_5V`, `+5V`, `+3V3`, `/VCCA`, `GND` | `J2`, `F1`, `U7`, `U3`, `U2`, `FB1`, `U1`, `A1` | `0.25–0.60 mm` tracks + `GND` (`F.Cu`/`B.Cu`) and `/LDO_5V` (`F.Cu`) zones | No netclasses in `.kicad_pro`, so both routers currently route power at `0.180 mm` unless net-level overrides are added |

---

## 6. Implications for Decision Ticket #435

1. **`grid-pathfinder` remediation:** Adaptive grid-pitch selection (or fine-pitch fallback when `min_pad_pitch < 2 × pitch`, e.g., selecting `0.125 mm` when a board has `0.40 mm`-pitch QFNs) immediately achieves **`0` DRC errors**, **`0.000 mm` close parallel run**, and **faster solve time** (`13.19 s` vs. `18.30 s`) on `micropetal_uno_r3` without altering any `.kicad_pro` design rules.
2. **`shape-pathfinder` remediation:** Fixing `shape-pathfinder` on `0.40 mm`-pitch QFNs requires addressing **both** (a) QFN fanout dispersal / staggered via-placement candidates so `0.600 mm` vias are not dropped onto `0.400 mm` pad-center rails (or supporting floor-compliant neckdown vias `0.45 / 0.20 mm` when `via_diameter + trace_width + clearance > pad_pitch`), and (b) once `U1` conflicts drop to `0`, `/PB9` will no longer be skipped by `post_opt`'s `SpreadPass`, which should also resolve the `9.657 mm` `XT-001` close parallel run.
3. **Diff-pair acceptance criteria on `micropetal_uno_r3`:** Because `micropetal_uno_r3` has **two** diff-pair segments (`Net-(U5-IO1)`/`Net-(U5-IO2)` with `J2` dual-pad interleaving + `R1` stub, and `/PA11`/`/PA12` 2-pin point-to-point) and `.kicad_pro` specifies `diff_pair_width = 0.20 mm`, `diff_pair_gap = 0.25 mm`, `#435` should distinguish baseline DRC cleanliness (`expect_pass: true`, `0` DRC errors) from diff-pair routing/skew acceptance criteria (e.g., whether `/PA11`/`/PA12` is the primary clean 2-pin coupled pair while `Net-(U5-IO1)`/`Net-(U5-IO2)` exercises multi-pad ESD/USB-C pass-through topology).
