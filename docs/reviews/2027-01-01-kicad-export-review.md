# KiCad Exported Solutions Review — 2027-01-01

- **Commit reviewed:** `f855011` (`main`) + `--export-kicad` / `--export-kicad-fills` (`KicadExportOptions::emit_zone_fills`)
- **Perspective:** `/kicad` skill (`analyze_pcb.py --full --proximity`) and `/emc` pre-compliance screening (`analyze_emc.py --pcb`, FCC Class B)
- **Scope:** All 10 real-world fixtures in [`fixtures/kicad/`](../../fixtures/kicad) exported for both `grid-pathfinder` (`GridRouter` + `PourPipeline`) and `shape-pathfinder` (`ShapeRouter` + `PourPipeline`), compared against the original KiCad reference routing (`30` boards total)
- **Reproduce:**
  ```bash
  cargo run --release -p pcb-bench -- --no-scenarios --no-svg --export-kicad target/kicad-export --export-kicad-fills -j 0
  ```

---

## Executive Summary

All **20 exported boards** (10 fixtures × 2 solvers) pass `/kicad`'s `analyze_pcb.py --full --proximity` with **zero new errors or warnings** relative to the KiCad reference boards:

- **PCB Layout (`analyze_pcb.py --full --proximity`):**
  - `0` new errors or warnings across all 20 exported boards (exact match with `reference`: `2` pre-existing `PM-002` placement errors on `kick_drum`, `62` warnings).
  - `0` `RT-001` connectivity errors (100% of signal, power, and poured `GND` nets connected).
  - `0` via-in-pad (`VP-001`), board-edge via (`BV-001`), keepout (`KO-001`), silkscreen (`SK-001`), or annular-ring regressions (`0.6/0.3 mm`, `0.15 mm` annular ring throughout).
  - 100% power-net width fidelity (`0.50 mm` for `±12V*`, `0.80 mm` for `PWR_IN_*`/`PWR_PROT_*`, `0.30/0.40 mm` on `envelope_follower`) and dedicated `In1.Cu` ground plane preserved on 4-layer `combined_unit`.
- **EMC Pre-Compliance Screening (`analyze_emc.py --pcb`, FCC Class B — heuristic, PCB-only):**
  - Both solvers substantially outperform the KiCad reference on total EMC risk (`reference`: `145` errors / `464` warnings → `shape-pathfinder`: `100` / `405` → `grid-pathfinder`: `60` / `288`).
  - However, the review surfaced **five concrete areas for improvement** across `ShapeRouter`, `GridRouter`, and `PourPipeline`.

---

## Quantitative Comparison

### PCB Layout & Zone Fill Ratios (`analyze_pcb.py --full --proximity`)

| Board | Ref (segs / vias) | `grid-pathfinder` (segs / vias) | `shape-pathfinder` (segs / vias) | Ref Fill (`F.Cu` / `B.Cu`) | Grid Fill (`F.Cu` / `B.Cu`) | Shape Fill (`F.Cu` / `B.Cu`) |
|---|---:|---:|---:|---:|---:|---:|
| `combined_unit` *(4L)* | 6,313 / 1,297 | 3,196 / 802 | 3,766 / 847 | 77% / 69% *(In1 91%, In2 86%)* | 79% / 74% *(In1 92%, In2 86%)* | 80% / 70% *(In1 92%, In2 87%)* |
| `drum_sequencer` | 3,218 / 650 | 1,820 / 504 | 1,744 / 334 | *(teardrops)* | 89% / 71% | 88% / 74% |
| `drum_sequencer_riser` | 100 / 19 | 45 / 7 | 51 / 1 | 82% / 86% | 81% / 88% | 82% / 88% |
| `envelope_follower` | 703 / 133 | 516 / 126 | 503 / 126 | 65% / 60% | 79% / 55% | 76% / 58% |
| `fm_drum` | 1,574 / 306 | 935 / 272 | 904 / 199 | 79% / 74% | 86% / 69% | 85% / 72% |
| `hi_hat` | 1,641 / 231 | 737 / 210 | 779 / 167 | 66% / 58% | 79% / 52% | 77% / 53% |
| `kick_drum` | 845 / 136 | 512 / 126 | 464 / 74 | 80% / 73% | 86% / 67% | 86% / 70% |
| `output_mixer_2` | 898 / 175 | 518 / 108 | 485 / 97 | 78% / 73% | 84% / 69% | 84% / 72% |
| `sample_breakout` | 7 / 2 | 5 / 0 | 5 / 0 | `—` / 92% | `—` / 96% | `—` / 96% |
| `snare_drum` | 1,087 / 182 | 586 / 127 | 601 / 104 | 76% / 72% | 86% / 64% | 85% / 66% |

### EMC Pre-Compliance Totals (`analyze_emc.py --pcb`, FCC Class B)

| Variant | Total Errors | Total Warnings | `GP-001` Ground Plane (err / warn) | `RP-001` Return Path (err / warn) | `CK-002` Clock (warn) | `XT-001` Crosstalk (warn / info) | `GP-004` Low Fill (warn) | `VS-001` Stitching (warn) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `reference` | 145 | 464 | 124 / 284 | 16 / 163 | 10 | 0 / 0 | 1 | 1 |
| `shape-pathfinder` | **100** (-31%) | **405** (-13%) | 78 / 239 | 17 / 148 | 8 | **1 / 1** | **2** | **2** |
| `grid-pathfinder` | **60** (-59%) | **288** (-38%) | **43 / 123** | **12 / 150** | **7** | 0 / 0 | **2** | 1 |

---

## Issues Surfaced & Recommended Changes

### 1. Close the `GP-001` Ground-Plane Crossing Gap in `ShapeRouter` (High Impact)
- **Evidence:** `shape-pathfinder` triggers **78 `GP-001` errors / 239 warnings** vs. **43 errors / 123 warnings** in `grid-pathfinder` (notably `combined_unit`: `19` vs `10` EMC errors; `drum_sequencer`: `22` vs `14`; `hi_hat`: `22` vs `14`; `kick_drum`: `6` vs `1`).
- **Root cause:** `ShapeRouter`'s pour-awareness penalties in [`crates/pcb-router-shape/src/pour_penalties.rs`](../../crates/pcb-router-shape/src/pour_penalties.rs) and A* edge scoring in [`crates/pcb-router-shape/src/astar.rs`](../../crates/pcb-router-shape/src/astar.rs) allow more long traces to slice across poured ground zones (and across voids in the opposite-layer reference plane) than [`crates/pcb-router-grid/src/pour_penalties.rs`](../../crates/pcb-router-grid/src/pour_penalties.rs).
- **Recommended change:**
  1. Compare and align the pour-cut / adjacent-plane-void penalty weights between [`crates/pcb-router-shape/src/pour_penalties.rs`](../../crates/pcb-router-shape/src/pour_penalties.rs) and [`crates/pcb-router-grid/src/pour_penalties.rs`](../../crates/pcb-router-grid/src/pour_penalties.rs).
  2. In `ShapeRouter` post-optimization ([`crates/pcb-router-shape/src/post_opt.rs`](../../crates/pcb-router-shape/src/post_opt.rs)), ensure rip-and-reoptimize / push-aside moves preserve adjacent reference-plane coverage rather than shortening wirelength at the expense of crossing a reference-plane void.

### 2. Eliminate `XT-001` Parallel-Trace Crosstalk in `ShapeRouter` (Medium Impact)
- **Evidence:** `shape-pathfinder` introduced 2 new `XT-001` crosstalk findings where both `reference` and `grid-pathfinder` had `0`:
  - `drum_sequencer` (`warning`): `Close trace spacing: T1_CLK / T1_STEP16`
  - `fm_drum` (`info`): `Close trace spacing: TRIG_RAW / TUNE2_BOT`
- **Root cause:** `ShapeRouter` routes at exact minimum clearance (`0` slack) along shared corridors without a soft spacing preference or parallel-run spreading pass, so adjacent signal/clock traces hug each other at minimum DRC gap for long parallel runs.
- **Recommended change:**
  1. Add a lightweight soft clearance preference (small cost bonus for staying `>= 2×` minimum clearance from foreign tracks when space is available) in [`crates/pcb-router-shape/src/astar.rs`](../../crates/pcb-router-shape/src/astar.rs), or
  2. Add a wire-spreading pass in [`crates/pcb-router-shape/src/post_opt.rs`](../../crates/pcb-router-shape/src/post_opt.rs) that nudges long parallel segments apart when DRC headroom exists—especially on nets with clock/trigger naming or long parallel overlap.

### 3. Rebalance `F.Cu` vs. `B.Cu` Routing on Dense 2-Layer Boards (`GP-004`) (Medium Impact)
- **Evidence:** Both solvers triggered a new `GP-004` (`Low ground plane fill ratio`) warning on `envelope_follower` (`B.Cu` fill dropped from `60%` in `reference` to `55%` in `grid-pathfinder` and `58%` in `shape-pathfinder`), and further reduced `B.Cu` fill on `hi_hat` (`58% → 52–53%`), even though `F.Cu` fill jumped by `+10%` to `+14%` (`65% → 76–79%` and `66% → 77–79%`).
- **Root cause:** Both routers strongly bias signal routing onto `B.Cu` on 2-layer boards (where SMD components sit on `F.Cu`), fragmenting the `B.Cu` ground plane below the `60%` threshold while leaving `F.Cu` comparatively empty.
- **Recommended change:**
  1. Track per-layer track density / pour-fragmentation cost on 2-layer poured boards in [`crates/pcb-router-grid/src/pour_penalties.rs`](../../crates/pcb-router-grid/src/pour_penalties.rs) and [`crates/pcb-router-shape/src/pour_penalties.rs`](../../crates/pcb-router-shape/src/pour_penalties.rs) so short `F.Cu` routes stay on `F.Cu` instead of dropping to `B.Cu` and splitting the bottom ground plane.
  2. Add a `GP-004` regression check (minimum poured plane fill ratio) to `pcb-harness` or `pcb-bench` metrics for 2-layer fixtures.

### 4. Enforce a Minimum Ground-Stitching Floor on Sparse 2-Layer Boards (`VS-001`) (Low–Medium Impact)
- **Evidence:** `shape-pathfinder` triggered a new `VS-001` (`Via stitching may be insufficient`) warning on `drum_sequencer_riser`: it routed the entire board with only `1` total via (vs `7` in `grid-pathfinder` and `19` in `reference`), leaving almost no cross-layer `GND` stitching between the `F.Cu` and `B.Cu` pours.
- **Root cause:** [`crates/pcb-pour/src/stitch.rs`](../../crates/pcb-pour/src/stitch.rs) places stitching vias only where needed to connect isolated pour islands; when all `GND` islands are already connected by THT pins, zero extra stitching vias are placed unless `--emi-stitch` ([`crates/pcb-pour/src/emi.rs`](../../crates/pcb-pour/src/emi.rs)) is enabled.
- **Recommended change:**
  1. Either enable lightweight baseline `GND` stitching (e.g., sparse perimeter/interior stitching when two poured layers share the same ground net and have `< N` cross-layer ties) in [`crates/pcb-pour/src/stitch.rs`](../../crates/pcb-pour/src/stitch.rs), or document `--emi-stitch` as recommended when exporting boards with `--export-kicad-fills` for fabrication/EMC review.

### 5. Reduce Remaining `RP-001` Return-Path & `CK-002` Clock Warnings (Medium Impact)
- **Evidence:** Even with `grid-pathfinder`, `12` `RP-001` errors / `150` warnings and `7` `CK-002` clock warnings remain across the 10 fixtures (`shape-pathfinder`: `17` / `148` `RP-001`, `8` `CK-002`).
- **Root cause:** Default `PourPipelineConfig` leaves `emi: EmiStitchingConfig::default()` (return-path vias around layer transitions disabled unless `--emi-stitch` is passed).
- **Recommended change:**
  1. Benchmark `pcb-bench --emi-stitch --export-kicad ... --export-kicad-fills` against `/emc` to measure how many `RP-001` and `VS-001` findings are eliminated automatically by [`crates/pcb-pour/src/emi.rs`](../../crates/pcb-pour/src/emi.rs).
  2. Consider enabling return-path stitching vias near signal layer transitions by default in [`crates/pcb-pour/src/config.rs`](../../crates/pcb-pour/src/config.rs) once DRC and via-budget impact on all 10 fixtures is verified.

---

## Verification Basis & Review Gaps

- **Run:** `analyze_pcb.py --full --proximity` and `analyze_emc.py --pcb` (FCC Class B) on all 30 `.kicad_pcb` files (`reference`, `grid-pathfinder`, `shape-pathfinder` × 10 fixtures).
- **Not applicable / skipped:** `analyze_schematic.py`, `cross_analysis.py`, `analyze_thermal.py`, `spice`, `analyze_gerbers.py`, and datasheet/lifecycle audits (the benchmark fixtures in [`fixtures/kicad/`](../../fixtures/kicad) contain `.kicad_pcb` + `.kicad_pro` only; no `.kicad_sch`, Gerbers, or `datasheets/` are present).
- **Strength of claims:** PCB layout facts (`RT-001`, `VP-001`, `BV-001`, `KO-001`, `PM-002`, fill ratios, trace widths, via counts) are raw-file verified; EMC findings (`GP-001`, `RP-001`, `XT-001`, `GP-004`, `VS-001`, `CK-002`) are heuristic pre-compliance screening results.
