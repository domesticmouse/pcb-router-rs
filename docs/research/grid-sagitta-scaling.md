# Audit: `pcb-router-grid` Chord-Sagitta Tunneling and Narrow-Net Scaling on KiCad Fixtures

> **Scope:** Primary-source audit of `crates/pcb-router-grid/src/{obstacles,seed,astar,grid,lib,pour_penalties}.rs`, `docs/adr/0004-octilinear-diagonal-edge-occupancy.md`, `docs/adr/0014-variable-width-routing-and-neckdown.md`, and all 10 boards in `fixtures/kicad/` (`manifest.json` + sibling `.kicad_pro` + `.kicad_pcb`) under `GridConfig::default()` (`pitch = 250_000 nm = 250 µm`, [`crates/pcb-router-grid/src/lib.rs:L58-L74`](../../crates/pcb-router-grid/src/lib.rs#L58-L74)).
>
> **Terminology:** Follows [`GLOSSARY.md`](../../GLOSSARY.md) (**Board Outline**, **Board Substrate**, **Centerline Distance**, **Edge-to-Edge Clearance**, **Signed Board Margin**, **Surface-Mount Pad (SMD)**, **Through-Hole Pad (THT)**, **Non-Plated Through-Hole (NPTH)**, **Through-Via**, **Power Layer**, **Zone Outline**, **Anti-Pad**, **Plane Fanout**, **Keepout**, **DRC Floor**, **Routing Target**, **Neckdown**).

---

## Executive Summary

1. **Orthogonal Chord-Sagitta & Small-Pad Diagonal Tunneling (Review Finding 10):**
   - `astar_search_to_tree` ([`astar.rs:L1452-L1501`](../../crates/pcb-router-grid/src/astar.rs#L1452-L1501)) performs **endpoint-only** obstacle checks for all orthogonal unit steps (`dx == 0 || dy == 0`, length `pitch = 250 µm`) across foreign pads, **Keepouts**, **Board Substrate** boundaries/cutouts, and fixed copper; diagonal moves (`is_diag`) have exact segment checks for static obstacles and fixed copper, but rely on an `s1`/`s2` side-cell guard for foreign pads (`astar.rs:L1494-L1500`).
   - **Analytical worst-case orthogonal sagitta** (`r - sqrt(r^2 - (pitch/2)^2)` for `r > pitch/2`, or full `r` when `r <= pitch/2`) at `pitch = 250 µm` across all 10 fixtures:
     - **Keepouts** (`R = half_t = 125.0 µm == pitch/2` at default `0.250 mm` width): **`125.00 µm`** (100% of track half-width on sharp corners; `4.46 µm` on the `3.005 mm` circular footprint keepouts at `0.500 mm` power width).
     - **Foreign Pads** (at `0.250 mm` trace / `0.200 mm` clearance): **`25.00 µm`** on `Rect` sharp corners (`R = 325 µm`, 9 of 10 fixtures), **`18.24 µm`** on `RoundRect` (`r_c = 112.5 µm`, `R = 437.5 µm`), **`14.39 µm`** on `sample_breakout` (`r_c = 225 µm`, `R = 550 µm`), and **`6.67–9.52 µm`** on `Circle`/`Oval` pads.
     - **Board Outline / Cutouts** (`R = edge_clearance + half_t`): **`15.10 µm`** (`edge_clearance = 400 µm`, `R = 525 µm`, 9 Konstruct/Eurorack fixtures) and **`12.63 µm`** (`edge_clearance = 500 µm`, `R = 625 µm`, `sample_breakout`).
     - **Fixed Copper** (tracks `w = 250 µm` / vias `d = 600 µm`, `clr = 200 µm`): **`17.71 µm`** (tracks, `R = 450 µm`) and **`12.63 µm`** (vias, `R = 625 µm`).
   - **Empirical lattice tunneling on the actual 10 fixtures** (`pitch = 250 µm`):
     - **Foreign pads (ortho):** `1` violating edge at default `0.250 mm` width on `drum_sequencer_riser` (`5.00 µm` on `SW10.4` `1.8 mm` Circle THT), plus `5` edges (`3.50 µm`) on `drum_sequencer` and `2` (`3.50 µm`) on `output_mixer_2` at the `.kicad_pro` **DRC Floor** `0.127 mm`.
     - **Keepouts (ortho):** `34` live violating edges at actual `0.500 mm` `Power` netclass width across 5 fixtures (`drum_sequencer`: 10 edges / `3.59 µm`; `output_mixer_2`: 10 / `3.59 µm`; `fm_drum`: 5 / `1.48 µm`; `hi_hat`: 5 / `3.59 µm`; `kick_drum`: 4 / `3.59 µm`) around 39-vertex circular footprint keepouts.
     - **Fixed copper (ortho, evaluated against reference copper):** `3,160` edge-feature pairs across 9 of 10 fixtures (`combined_unit`: `1,239`, max `12.91 µm`; `drum_sequencer`: `618`, max `14.88 µm`).
     - **Small-pad diagonal tunneling (`r_pad + half_t + clr <= pitch / sqrt(2) = 176.78 µm`):** **`0` pads** on all 10 fixtures (both analytically and empirically). The smallest `min_extent / 2 + half_t + clr` is **`550.0 µm`** (`0.60 × 0.45 mm` `RoundRect` pads on 7 fixtures; requires `pitch >= 777.8 µm` to trigger).
   - **Memory headroom vs. ADR-0004 (`64 MiB` `PadObstacleGrid`, `512 MiB` `GridEngine`):** `combined_unit` (`1,872,292` cells) uses **`7.14 MiB`** (`4 B/cell`, `11.2%` of cap) for `PadObstacleGrid` and **`66.07 MiB`** unconditional (`37 B/cell`) / **`69.64 MiB`** unseeded / **`83.92 MiB`** seeded (`16.4%` of cap) for `GridEngine`. Because **`static_flags: Vec<u8>` has 4 unused bits (`0x10..0x80`)**, **Option (d) Hybrid** eliminates all static, pad, and fixed-copper ortho/diag tunneling at **`0 B/cell`** extra memory (`PadObstacleGrid` stays `7.14 MiB`, `GridEngine` stays `66.07–83.92 MiB`) while skipping BVH queries on **`91.7%–99.0%`** of unblocked 3D cells (`96.8%` on `combined_unit` at default width).

2. **Narrow-Net Scaling (`base_w` Annular Restamping & Per-Call `Vec<bool>` Masks):**
   - **Current 10 fixtures:** `manifest.json` defines `0` `rules.nets` overrides; all 9 `.kicad_pro` files define only `Default` (`0.250 mm`) and wider power classes (`0.300–0.800 mm`), and `sample_breakout` uses `RuleSource::Default` (`0.250 mm`). Thus **`0` nets across all 10 fixtures** have `effective_trace_width < rules.trace_width`; `base_w` resolves to `0.250 mm`, **`0` `Vec<bool>` masks** are allocated, and only **`0–16` wide nets (`0%–14.6%`, `5.1%` on `combined_unit`)** trigger `apply_annular_net_deltas`.
   - **Latent `O(N^2 * L)` cliff & per-call allocation churn:** Introducing even **1 narrow net** (e.g., at the fixtures' own `.kicad_pro` `min_track_width = 0.127 mm`) drops `base_w` from `0.250 mm` to `0.127 mm` (`grid.rs:L509-L523`), flipping `exceeds_base_rule` from `16/312` (`5.1%`) to **`311/312` (`99.7%`)** on `combined_unit` (`6/188` to **`187/188`** on `drum_sequencer`). Because `PairwiseAnnulusHalos::new` (`grid.rs:L240`) marks `is_empty = false` whenever `req_tt > a.r_tt + 1e-6` even when the discrete `HaloTable` has **0 offsets**, `apply_annular_net_deltas` jumps **19.4×** on `combined_unit` (`9,952 -> 193,442` `collect_route_halo_cells` calls per PathFinder iteration, or `290,163` with an observer) and **31.2×** on `drum_sequencer` (`2,244 -> 69,938`). Simultaneously, every `route_net` call for a narrow net allocates & drops `1 B/cell` (`1.79 MiB` on `combined_unit`) in `obstacles.rs:L306` plus `3 B/cell` (`5.36 MiB`) in `seed.rs:L272-L277` when seeded (`7.14 MiB/call` combined).
   - **Recommended fix:** Anchor `base_w` at modal/default width (`board.rules.trace_width`), split `PairwiseAnnulusHalos` empty-table vs. stub-annulus checks, handle the `K` narrow nets via dedicated narrow-net clearance verification (or `anchor \ core` subtraction), and replace transient `Vec<bool>` masks with monotonicity-filtered lazy BVH queries (`0 B/cell`, reusing `pad_trees` + fixed-copper BVH) or a lazily allocated reusable bitpacked `Vec<u8>` scratch buffer with dirty-index reset.

---

## Section 1: Orthogonal Chord-Sagitta and Small-Pad Diagonal Obstacle Tunneling (Review Finding 10)

### 1.1 Primary-Source Mechanism Audit

Inspection of `crates/pcb-router-grid/src/{obstacles,seed,astar,grid,lib}.rs` alongside [`docs/adr/0004-octilinear-diagonal-edge-occupancy.md`](../../docs/adr/0004-octilinear-diagonal-edge-occupancy.md) reveals an asymmetry between diagonal and orthogonal transitions, and between static/fixed obstacles and pads:

| Obstacle Class | Orthogonal Step `(x,y)->(x±1,y)` / `(x,y±1)` | Diagonal Step `(x,y)->(x±1,y±1)` | Primary Source Citations |
|---|---|---|---|
| **Board Substrate** outline & cutouts | **Endpoint-only** (`STATIC_TRACK_BLOCKED = 0x01`, `point_to_board_margin_nm < edge_t`); no segment check | **Exact segment check** (`STATIC_DIAG_SLASH_BLOCKED = 0x04` / `STATIC_DIAG_BSLASH_BLOCKED = 0x08`, `segment_to_board_margin_nm` + `is_segment_board_margin_at_least` for non-base widths) | `grid.rs:L26-L29, L779-L882`, `obstacles.rs:L472-L525`, `astar.rs:L1458-L1493` |
| `tracks`-blocking **Keepouts** | **Endpoint-only** (`STATIC_TRACK_BLOCKED`, `point_to_keepout_distance_nm < half_t`); no segment check | **Exact segment check** (`STATIC_DIAG_*`, `segment_to_keepout_distance_nm` + `track_keepout_trees` BVH for non-base widths) | `grid.rs:L779-L882`, `obstacles.rs:L528-L591`, `astar.rs:L1458-L1493` |
| **Foreign Pads** (`PadObstacleGrid`) | **Endpoint-only** (`pad_occ_track[nidx] > 0`, `point_to_pad_distance_nm < half_t + eff_clr`); no segment check | **Side-cell guard only** (`s1 = (c.x+dx, c.y, l)`, `s2 = (c.x, c.y+dy, l)` checked via `pad_obstacles.is_track_blocked`); **no** diagonal edge occupancy array | `obstacles.rs:L46-L81, L92-L105, L178-L183`, `astar.rs:L1460, L1494-L1500`, `ADR-0004:L16` |
| **Fixed Copper** (`FixedCopperObstacles`, seeded tracks/vias) | **Endpoint-only** (`occ_track[nidx] > 0`, `point_to_segment_distance_nm` / `distance_nm < req_t`); no orthogonal edge array | **Exact segment check** (`occ_slash` / `occ_bslash`, `segment_to_segment_distance_nm` / `point_to_segment_distance_nm < req_t`) | `seed.rs:L13-L24, L158-L183, L504-L539`, `astar.rs:L1461, L1487-L1491` |
| **Dynamic Routed Nets** (`occ_*`) | Exact via disk halos (`HaloTable::tt`, `vt`) — lattice-aligned segments cannot dip orthogonally into another lattice-aligned segment without endpoint/diagonal overlap | Exact via directional `occ_diag_slash` / `occ_diag_bslash` + `build_diag_to_point_annulus` (`ADR-0004`) | `grid.rs:L93-L143, L1533-L1598`, `astar.rs:L1528-L1551`, `ADR-0004:L3` |

**Why both defects occur geometrically:**

1. **Orthogonal chord-sagitta tunneling:** When an orthogonal grid edge `[p0, p1]` of length `pitch` has both endpoints just outside an obstacle's Minkowski exclusion boundary of corner/arc radius `R` (`dist(p0, center) >= R`, `dist(p1, center) >= R`), the midpoint `m = (p0 + p1)/2` dips inside the exclusion disk by the chord sagitta:
   - For `R > pitch / 2`: $\text{sagitta}(R, p) = R - \sqrt{R^2 - (p/2)^2}$ (monotonically **decreasing** in `R`, so smaller radii produce strictly larger violations).
   - For `R <= pitch / 2`: an obstacle vertex or small circular exclusion disk centered at `m` leaves both `p0` and `p1` unblocked (`dist = pitch/2 >= R`), allowing the orthogonal trace centerline to pass **directly through the obstacle**, yielding a violation of up to **`R`** (or even jumping entirely across a thin feature narrower than `pitch - 2R`).
2. **Small-pad diagonal tunneling across `s1`/`s2`:** On a unit grid square with corners `(0,0)`, `(1,1)` (the `/` diagonal) and orthogonal side cells `s1 = (1,0)`, `s2 = (0,1)`, the square center `(0.5, 0.5) * pitch` is equidistant from all four corners at `pitch / sqrt(2)` (`176.7767 µm` at `pitch = 250 µm`). Any circular pad of radius `r_pad` centered at `(0.5, 0.5) * pitch` leaves **all four corners** (`c`, `n`, `s1`, `s2`) unblocked whenever:
   $$r_{\text{pad}} + \frac{w_{\text{trace}}}{2} + c_{\text{eff}} \le \frac{\text{pitch}}{\sqrt{2}}$$
   letting the diagonal move pass directly through the pad center despite the `s1`/`s2` guard in `astar.rs:L1494-L1500`.

### 1.2 Quantitative Audit Across All 10 `fixtures/kicad/` Boards

All 10 fixtures in `fixtures/kicad/` run under `GridConfig::default()` (`pitch = 250 µm`, `pitch / 2 = 125.0 µm`, `pitch / sqrt(2) = 176.78 µm`; see `crates/pcb-router-grid/tests/harness.rs:L14-L16` and `crates/pcb-bench/src/main.rs`). Effective design rules come from sibling `.kicad_pro` files (`RuleSource::KicadPro`) on 9 boards and `DesignRules::default()` (`RuleSource::Default`) on `sample_breakout` (`fixtures/kicad/manifest.json` contains no `rules` overrides).

#### Table 1.1: Fixture Rules, Feature Inventory, and Analytical Worst-Case Orthogonal Sagitta (`pitch = 250 µm`, Default `0.250 mm` Trace / `0.200 mm` Clearance)

*Note on effective radius `R` for pads:* A `Rect` pad's sharp 90° corner has `r_corner = 0`, giving Minkowski exclusion radius `R = half_t + clr = 325.0 µm`; a `RoundRect` corner has `R = corner_radius + half_t + clr`; a `Circle`/`Oval` pad has `R = min_extent/2 + half_t + clr`. For **Keepouts**, `R = half_t = 125.0 µm` (sharp corner); for circular footprint keepouts (`3.005 mm` diameter, 39-vertex polygons), `R_arc ≈ 1502.5 + half_t`. For **Board Outline / Cutouts**, `R = edge_clearance + half_t`. For **Fixed Copper**, `R_track = min_ref_w/2 + half_t + clr = 450.0 µm` (`w = 250 µm`) and `R_via = min_ref_vd/2 + half_t + clr = 625.0 µm` (`d = 600 µm`).

| Fixture | Layers & Outline (`mm`) | Grid (`nx×ny×nl`) | `edge_clr` (`µm`) | Pads (`Rect` / `RRect` / `Circ` / `Oval`) | Track Keepouts (`Rect`/`Poly`) | Cutouts / Non-Rect Outline | Max Pad Sagitta (`µm`) [`Rect` / `RRect` / `Circ`] | Keepout Sharp Sagitta (`µm`) [`R=125µm`] | Outline / Cutout Sagitta (`µm`) | Fixed Copper Sagitta (`µm`) [`Track`/`Via`] |
|---|---|---:|---:|---|---:|---|---:|---:|---:|---:|
| `combined_unit` | 4L (`F,In1:Pwr,In2,B`), `270.0×108.0` | `1081×433×4` (`1,872,292`) | `400` | `1399` (`76`/`1035`/`270`/`18`) | `30` (`1`/`29`) | `0` / No | **`25.00`** / `18.24` / `9.52` | **`125.00`** | `15.10` | `17.71` / `12.63` |
| `drum_sequencer` | 2L (`F,B`), `170.38×108.0` | `682×433×2` (`590,612`) | `400` | `790` (`35`/`620`/`135`/`0`) | `17` (`1`/`16`) | `0` / No | **`25.00`** / `18.24` / `9.52` | **`125.00`** | `15.10` | `17.71` / `12.63` |
| `fm_drum` | 2L (`F,B`), `78.9×108.0` | `316×433×2` (`273,656`) | `400` | `386` (`17`/`295`/`70`/`4`) | `6` (`1`/`5`) | `0` / No | **`25.00`** / `18.24` / `9.52` | **`125.00`** | `15.10` | `17.71` / `12.63` |
| `output_mixer_2` | 2L (`F,B`), `58.6×108.0` | `235×433×2` (`203,510`) | `400` | `252` (`21`/`144`/`87`/`0`) | `11` (`1`/`10`) | `0` / No | **`25.00`** / `18.24` / `9.52` | **`125.00`** | `15.10` | `17.71` / `12.63` |
| `kick_drum` | 2L (`F,B`), `48.5×108.0` | `195×433×2` (`168,870`) | `400` | `243` (`13`/`160`/`66`/`4`) | `5` (`1`/`4`) | `0` / No | **`25.00`** / `18.24` / `9.52` | **`125.00`** | `15.10` | `17.71` / `12.63` |
| `snare_drum` | 2L (`F,B`), `48.5×108.0` | `195×433×2` (`168,870`) | `400` | `288` (`15`/`210`/`57`/`6`) | `6` (`1`/`5`) | `0` / No | **`25.00`** / `18.24` / `9.52` | **`125.00`** | `15.10` | `17.71` / `12.63` |
| `hi_hat` | 2L (`F,B`), `38.3×108.0` | `154×433×2` (`133,364`) | `400` | `301` (`10`/`234`/`53`/`4`) | `6` (`1`/`5`) | `0` / No | **`25.00`** / `18.24` / `9.52` | **`125.00`** | `15.10` | `17.71` / `12.63` |
| `envelope_follower` | 2L (`F,B`), `30.0×108.0` | `121×433×2` (`104,786`) | `400` | `202` (`9`/`130`/`55`/`8`) | `4` (`0`/`4`) | `0` / No | **`25.00`** / `16.74` / `9.52` | **`125.00`** | `15.10` | `17.71` / `12.63` |
| `drum_sequencer_riser` | 2L (`F,B`), `97.8×27.6` | `392×111×2` (`87,024`) | `400` | `49` (`5`/`0`/`44`/`0`) | `1` (`1`/`0`) | `0` / No | **`25.00`** / n/a / `6.67` | **`125.00`** | `15.10` | `17.71` / `12.63` |
| `sample_breakout` | 2L (`F,B`), `24.0×16.0` | `97×65×2` (`12,610`) | `500` | `6` (`0`/`4`/`1`/`1`) | `1` (`1`/`0`) | `1` (71v) / Yes (29v) | **`14.39`** (n/a / `14.39` / `7.65`) | **`125.00`** | `12.63` | `17.71` / `12.63` |

*Width sensitivity:* At the fixtures' `.kicad_pro` **DRC Floor** (`w = 0.127 mm`, `half_t = 63.5 µm`), sharp-corner **Keepout** `R = 63.5 µm < pitch/2 = 125.0 µm` allows full centerline penetration into a keepout corner (`>= 63.5 µm` violation, or `125 µm` straight through a thin feature); `Rect` pad corner radius drops to `R = 263.5 µm`, raising worst-case pad sagitta from `25.00 µm` to **`31.54 µm`**; and board-edge sagitta rises from `15.10 µm` to **`17.16 µm`** (`R = 463.5 µm`). Conversely, on `0.500 mm` `Power` nets (`half_t = 250 µm`), keepout sharp-corner sagitta drops to `33.49 µm` (`R = 250 µm`), while circular `3.005 mm` keepouts (`R ≈ 1752.5 µm`) have theoretical arc sagitta `4.46 µm`.

#### Table 1.2: Empirical Lattice Scan of Actual Violating Edges & Small-Pad Diagonal Vulnerability (`pitch = 250 µm`)

Every unit orthogonal edge `(x,y)-(x+1,y)` and `(x,y)-(x,y+1)` and unit diagonal square with all endpoints/side-cells unblocked was tested directly against `pcb_core::distance::{segment_to_pad_distance_nm, segment_to_keepout_distance_nm, segment_to_board_margin_nm, segment_to_segment_distance_nm, point_to_segment_distance_nm}` on each fixture's actual `GridGeom`:

| Fixture | Emp. Pad Ortho Violations (Default `0.25mm`) | Emp. Pad Ortho Violations (Floor `0.127mm`) | Emp. Keepout Ortho Violations (`0.50mm` Power) | Emp. Outline / Cutout Ortho Violations | Emp. Fixed-Copper Ortho Violations (Ref Copper) | Pads with `r_pad + half_t + clr <= 176.78 µm` | Smallest Pad (`min_extent`, shape, netclass) | Min `r_pad + half_t + clr` (`µm`) & Min Trigger Pitch (`µm`) |
|---|---|---|---|---|---:|---:|---|---:|
| `combined_unit` | `0` | `0` | `0` | `0` | `1,239` (max **`12.91 µm`**) | **`0`** | `450 µm` (`S_VD13.1`, `600×450 µm` `RoundRect`, `Default`) | `550.0` (pitch `>= 777.8`) |
| `drum_sequencer` | `0` | `5` (max **`3.50 µm`**, `SW7.4`) | **`10`** (max **`3.59 µm`**) | `0` | `618` (max **`14.88 µm`**) | **`0`** | `450 µm` (`VD15.1`, `600×450 µm` `RoundRect`, `Default`) | `550.0` (pitch `>= 777.8`) |
| `drum_sequencer_riser` | **`1`** (max **`5.00 µm`**, `SW10.4` `1.8mm` Circ) | `0` | `0` | `0` | `14` (max **`14.21 µm`**) | **`0`** | `1700 µm` (`SW13.NPTH`, `1.7mm` `Circle`, unconn.) | `1175.0` (pitch `>= 1661.7`) |
| `envelope_follower` | `0` | `0` | `0` (`0.3/0.4mm`) | `0` | `6` (`< 0.01 µm`) | **`0`** | `600 µm` (`D3.1`, `1475×600 µm` `RoundRect`, `Default`) | `625.0` (pitch `>= 883.9`) |
| `fm_drum` | `0` | `0` | **`5`** (max **`1.48 µm`**) | `0` | `225` (max **`12.91 µm`**) | **`0`** | `450 µm` (`VD8.1`, `600×450 µm` `RoundRect`, `Default`) | `550.0` (pitch `>= 777.8`) |
| `hi_hat` | `0` | `0` | **`5`** (max **`3.59 µm`**) | `0` | `393` (max **`9.10 µm`**) | **`0`** | `450 µm` (`VD8.1`, `600×450 µm` `RoundRect`, `Default`) | `550.0` (pitch `>= 777.8`) |
| `kick_drum` | `0` | `0` | **`4`** (max **`3.59 µm`**) | `0` | `167` (max **`5.85 µm`**) | **`0`** | `450 µm` (`VD6.1`, `600×450 µm` `RoundRect`, `Default`) | `550.0` (pitch `>= 777.8`) |
| `output_mixer_2` | `0` | `2` (max **`3.50 µm`**, `J_PWR.8`) | **`10`** (max **`3.59 µm`**) | `0` | `269` (max **`13.34 µm`**) | **`0`** | `450 µm` (`VD4.1`, `600×450 µm` `RoundRect`, `Default`) | `550.0` (pitch `>= 777.8`) |
| `sample_breakout` | `0` | n/a | n/a | `0` | `0` | **`0`** | `900 µm` (`J1.1`, `1400×900 µm` `RoundRect`, `Default`) | `775.0` (pitch `>= 1096.0`) |
| `snare_drum` | `0` | `0` | `0` | `0` | `229` (max **`9.10 µm`**) | **`0`** | `450 µm` (`VD8.1`, `600×450 µm` `RoundRect`, `Default`) | `550.0` (pitch `>= 777.8`) |

**Key empirical findings:**
1. **Orthogonal chord-sagitta tunneling is already live on the repository's own fixtures:**
   - **Pads:** `drum_sequencer_riser` has a real `5.00 µm` violating orthogonal edge (`V(119,75)`) at its default `0.250 mm` rule against `SW10.4` (`Circle`, `d = 1.8 mm`), and `drum_sequencer` / `output_mixer_2` expose `7` more pad-sagitta edges (`3.50 µm`) at `0.127 mm`.
   - **Keepouts:** `34` live orthogonal edges violate the 39-vertex circular `3.005 mm` footprint keepouts (`XS*_KEEPOUT_1`, e.g., `XS5_KEEPOUT_1`, `XS14_KEEPOUT_1`, `XS13_KEEPOUT_1`, `XS6_KEEPOUT_1` on `drum_sequencer`) by `1.48–3.59 µm` for actual `0.500 mm` `Power` nets. (The only reason `pcb-drc` passes today is that A\* did not route a `Power` net onto those exact grazing edges.)
   - **Fixed copper:** `PourPipeline` seeds `GridRouter` with `Plane Fanout` `locked_tracks` and `locked_vias` ([`crates/pcb-pour/src/pipeline.rs:L441-L447`](../../crates/pcb-pour/src/pipeline.rs#L441-L447)) and locks all routed copper during Tier-2/3 pour recovery ([`crates/pcb-pour/src/recovery.rs:L421-L423, L674-L676`](../../crates/pcb-pour/src/recovery.rs#L421-L423)). Because `FixedCopperObstacles` (`seed.rs:L16-L19`) tracks `occ_slash`/`occ_bslash` but **not** orthogonal edges, off-grid tracks/vias expose up to `12.91–14.88 µm` orthogonal chord-sagitta violations (`1,239` edge-feature pairs on `combined_unit`'s reference copper).
2. **Small-pad diagonal tunneling (`s1`/`s2` bypass) has `0` vulnerable pads on all 10 current fixtures:**
   - Even setting `r_pad = 0` (worst-case sharp corner of a `Rect` pad), `half_t + clr = 125 + 200 = 325.0 µm > 176.78 µm` (`pitch / sqrt(2)`) on every fixture. Including the smallest pad half-extent (`225 µm` on `600×450 µm` `RoundRect` `Default`-class pads), `r_pad + half_t + clr >= 550.0 µm` (3.1× above `176.78 µm`).
   - Diagonal pad tunneling only becomes reachable if a caller configures a coarser grid (`pitch >= 777.8 µm` on current fixtures, or `pitch >= 459.6 µm` for a `Rect` corner) **or** imports a fine-pitch HDI/BGA board with `trace_width + 2*clearance + d_pad <= 353.55 µm` (e.g., `0.10 mm` trace, `0.10 mm` clearance, `0.15 mm` pad -> `r_pad + half_t + clr = 225 µm`, still above `176.78 µm`; requires e.g. `0.075 mm` trace + `0.075 mm` clearance + `0.12 mm` BGA micro-pad = `172.5 µm <= 176.78 µm` at `0.25 mm` pitch).

### 1.3 Exact Per-Cell Memory Accounting vs. ADR-0004 Ceilings

From `PadObstacleGrid::heap_bytes` ([`obstacles.rs:L449-L462`](../../crates/pcb-router-grid/src/obstacles.rs#L449-L462)), `GridEngine::heap_bytes` ([`grid.rs:L933-L1008`](../../crates/pcb-router-grid/src/grid.rs#L933-L1008)), `PourPenaltyGrid::heap_bytes` ([`pour_penalties.rs:L142-L144`](../../crates/pcb-router-grid/src/pour_penalties.rs#L142-L144)), `AntipadWebGrid::heap_bytes` ([`pour_penalties.rs:L590-L601`](../../crates/pcb-router-grid/src/pour_penalties.rs#L590-L601)), and `FixedCopperObstacles::heap_bytes` ([`seed.rs:L647-L658`](../../crates/pcb-router-grid/src/seed.rs#L647-L658)):

#### Exact Byte-Per-Cell Formula (`N = nx * ny * nl`, `P = nx * ny`)

| Owner / Buffer | Element Type | Bytes / 3D Cell | Conditional? | Source Citation |
|---|---|---:|---|---|
| `PadObstacleGrid::pad_occ_track` | `u16` | `2` | Unconditional | `obstacles.rs:L94, L131` |
| `PadObstacleGrid::pad_occ_via` | `u16` | `2` | Unconditional | `obstacles.rs:L96, L132` |
| **Subtotal: `PadObstacleGrid`** | | **`4 B/cell`** | **Unconditional** (ADR-0004 cap: **`64 MiB`**) | `grid.rs:L1733-L1736` |
| `GridEngine::static_flags` | `u8` | `1` | Unconditional (4 of 8 bits currently used) | `grid.rs:L26-L29, L667` |
| `occ_track`, `occ_via`, `occ_diag_slash`, `occ_diag_bslash` | `4 × u16` | `8` | Unconditional | `grid.rs:L678-L681` |
| `history`, `history_diag` | `2 × u32` | `8` | Unconditional | `grid.rs:L692-L693` |
| `g_score`, `parent`, `seen_gen`, `tree_gen` | `4 × u32` | `16` | Unconditional | `grid.rs:L695-L699` |
| **Subtotal: Unconditional `GridEngine` (incl. `PadObstacleGrid`)** | | **`37 B/cell`** | **Unconditional** (`ADR-0004:L14`) | `grid.rs:L973-L1004` |
| `PourPenaltyGrid::penalized_zone` | `u32` | `+4` | Only when `pour_cross_cost > 0` & penalized Signal/Mixed zone exists | `pour_penalties.rs:L58, L143` |
| `AntipadWebGrid` (`zone_owner: u32`, `static_count: u16`, `dyn_count: u16`) | `8 B / 2D plane` | `+8 × n_pwr / nl` | Only per `Power` layer with a **Zone Outline** | `pour_penalties.rs:L161-L166, L222, L253, L379` |
| `FixedCopperObstacles` (`occ_track`, `occ_via`, `occ_slash`, `occ_bslash`) | `4 × u16` | `+8` | Only when seeded with fixed/locked copper (`!is_empty()`) | `seed.rs:L71-L74, L650-L653` |
| Auxiliary BVHs (`pad_trees`, `track_keepout_trees`, `outline/cutouts_indexed`) | `AabbTree` | `O(pads + ko)` | `170.4 KiB` on `combined_unit`, `62.4 KiB` on `drum_sequencer` | `grid.rs:L545-L584, L948-L971` |

#### Table 1.3: Actual Memory Footprint on Largest Fixtures vs. ADR-0004 Ceilings (`1 MiB = 1,048,576 B`)

| Fixture | Total 3D Cells `N` | `PadObstacleGrid` (`4 B/c`) vs. `64 MiB` | Uncond. `GridEngine` (`37 B/c`) | `PourPenalty` (`+4 B/c`) | `AntipadWeb` (`8 B/2D/pwr`) | Unseeded Total | Seeded Total (`+8 B/c`) vs. `512 MiB` |
|---|---:|---:|---:|---:|---:|---:|---:|
| **`combined_unit`** | **`1,872,292`** | **`7.14 MiB`** (`11.2%`) | `66.07 MiB` | `0.00 MiB` (off) | `3.57 MiB` (1 plane) | **`69.64 MiB`** | **`83.92 MiB`** (`16.4%`) |
| **`drum_sequencer`** | **`590,612`** | **`2.25 MiB`** (`3.5%`) | `20.84 MiB` | `2.25 MiB` (on) | `0.00 MiB` | **`23.09 MiB`** | **`27.60 MiB`** (`5.4%`) |
| `fm_drum` | `273,656` | `1.04 MiB` (`1.6%`) | `9.66 MiB` | `1.04 MiB` (on) | `0.00 MiB` | `10.70 MiB` | `12.79 MiB` (`2.5%`) |
| `output_mixer_2` | `203,510` | `0.78 MiB` (`1.2%`) | `7.18 MiB` | `0.78 MiB` (on) | `0.00 MiB` | `7.96 MiB` | `9.51 MiB` (`1.9%`) |
| `kick_drum` / `snare_drum` | `168,870` | `0.64 MiB` (`1.0%`) | `5.96 MiB` | `0.64 MiB` (on) | `0.00 MiB` | `6.60 MiB` | `7.89 MiB` (`1.5%`) |
| `hi_hat` | `133,364` | `0.51 MiB` (`0.8%`) | `4.71 MiB` | `0.51 MiB` (on) | `0.00 MiB` | `5.21 MiB` | `6.23 MiB` (`1.2%`) |
| `envelope_follower` | `104,786` | `0.40 MiB` (`0.6%`) | `3.70 MiB` | `0.40 MiB` (on) | `0.00 MiB` | `4.10 MiB` | `4.90 MiB` (`1.0%`) |
| `drum_sequencer_riser` | `87,024` | `0.33 MiB` (`0.5%`) | `3.07 MiB` | `0.33 MiB` (on) | `0.00 MiB` | `3.40 MiB` | `4.07 MiB` (`0.8%`) |
| `sample_breakout` | `12,610` | `0.05 MiB` (`0.1%`) | `0.44 MiB` | `0.05 MiB` (on) | `0.00 MiB` | `0.49 MiB` | `0.59 MiB` (`0.1%`) |
| *`MAX_GRID_CELLS` limit* (`grid.rs:L257`) | *`20,000,000`* | *`76.29 MiB`* | *`705.72 MiB`* | *`+76.29 MiB`* | *varies* | *`782.0 MiB`* | *`934.6 MiB`* |

*(Plus `~0.17 MiB` BVH/table overhead on `combined_unit`, `~0.06 MiB` on `drum_sequencer`, and the active A\* `BinaryHeap<HeapItem>`.)*

### 1.4 Mitigation Options Comparison

#### Option (a): Edge-Blocked Bitfields & Refcounted Edge Arrays (`static_flags` + `PadObstacleGrid` + `FixedCopperObstacles`)
- **Design:**
  - Pack `STATIC_ORTHO_E_BLOCKED = 0x10` and `STATIC_ORTHO_N_BLOCKED = 0x20` into the 4 unused bits of `static_flags: Vec<u8>` (`0 B/cell`).
  - Because foreign pads must support per-net unstamping (`begin_net`/`end_net`) across overlapping pads, `PadObstacleGrid` cannot use a single boolean bitfield; it requires 4 per-edge refcount arrays (`pad_occ_ortho_e`, `pad_occ_ortho_n`, `pad_occ_diag_slash`, `pad_occ_diag_bslash`): **`+8 B/cell`** with `Vec<u16>` (matching `pad_occ_track`/`pad_occ_via`) or **`+4 B/cell`** with overflow-checked `Vec<u8>`.
  - `FixedCopperObstacles` adds `occ_ortho_e`, `occ_ortho_n: Vec<u16>` (**`+4 B/cell`** when seeded).
- **Memory on `combined_unit` (`1,872,292` cells):**
  - `PadObstacleGrid`: `7.14 MiB` -> **`21.43 MiB`** (`u16`, `33.5%` of `64 MiB` cap) or **`14.28 MiB`** (`u8`, `22.3%` of cap).
  - `GridEngine` (seeded): `83.92 MiB` -> **`105.35 MiB`** (`u16`, `20.6%` of `512 MiB` cap) or **`98.21 MiB`** (`u8`).
- **Runtime:** `O(1)` per A\* step (1 extra array load per move), **zero** A\* branch/BVH overhead; however, `PadObstacleGrid::new`, `begin_net`, `end_net`, and `FixedCopperObstacles::stamp_feature` run 4 extra `segment_to_pad_distance_nm` / `segment_to_segment_distance_nm` evaluations per cell (`~5–8×` init/override stamping cost) and increase L2/L3 cache pressure across `4` more full-grid arrays.

#### Option (b): Pure Lazy Exact BVH Segment Verification Near Obstacle AABBs
- **Design:** Keep `static_flags` and `PadObstacleGrid` unchanged (`0 B/cell`), add per-layer `AabbTree`s over `fixed_copper.tracks` and `fixed_copper.vias` (`~56 B/feature`), and query `pad_trees[l]`, `track_keepout_trees[l]`, `outline_indexed`/`cutouts_indexed`, and fixed-copper BVHs on every unblocked A\* planar step.
- **Memory:** **`+0 B/cell`** (`< 0.1 MiB` for fanout fixed-copper BVHs).
- **Runtime:** **Prohibitive if unguarded.** Every A\* node pop expands up to 8 planar neighbors; querying 2–4 BVHs per neighbor across millions of expansions on `combined_unit` runs BVH traversals even in the `75%–98%` of open routing space far from obstacles, severely regressing `ns_per_pop`.

#### Option (c): Sagitta-Inflated Node Grids (`R_inflated = R + sagitta(R, pitch)`)
- **Design:** Inflate node-stamping radii by the worst-case sagitta (`+25.00 µm` on pads, `+125.00 µm` on keepouts, `+15.10 µm` on board edges, `+17.71 µm` on fixed copper).
- **Memory:** **`+0 B/cell`**.
- **Runtime:** `O(1)` per A\* step, zero extra init or runtime work.
- **Correctness / Routability Verdict (Reject — same failure mode rejected in `ADR-0004:L8`):**
  1. Over-blocks **straight** orthogonal channels parallel to pad edges (where sagitta is `0`), pinching tight IC escape corridors by up to `50 µm` across adjacent pads.
  2. Doubles keepout exclusion radius at default `0.250 mm` width (`125 µm -> 250 µm`), and still **fails to prevent** corner/thin-keepout tunneling whenever `active_w < pitch` (`half_t < pitch/2`) unless inflated to a full `pitch/2 = 125 µm`.
  3. **Does not fix** small-pad diagonal tunneling unless inflated all the way to `pitch / sqrt(2) = 176.78 µm` (almost a full grid pitch).

#### Option (d): Hybrid — Static Edge Bits in Unused `static_flags` + Proximity-Bit-Guarded Lazy BVH for Pads & Fixed Copper (**Recommended**)
- **Design:** Utilize all **4 currently unused bits** of `static_flags: Vec<u8>` (`grid.rs:L26-L29, L407`) at **`0 B/cell`** extra memory:
  - `0x10` (`STATIC_ORTHO_E_BLOCKED`) & `0x20` (`STATIC_ORTHO_N_BLOCKED`): Stamped once in `populate_static_obstacles` (`obstacles.rs:L495-L591`) with exact `segment_to_board_margin_nm` and `segment_to_keepout_distance_nm` at `board.rules.trace_width`, with a monotonicity-filtered `is_ortho_statically_blocked` fast-path mirroring `is_diag_statically_blocked` (`grid.rs:L835-L882`). Completely eliminates the `34` live keepout ortho violations and all outline/cutout sagitta at `O(1)` cost.
  - `0x40` (`PAD_EDGE_NEARBY`): Stamped during `PadObstacleGrid::new` on every cell `(x, y, l)` with `point_to_pad_distance_nm(pt, pad) < max_req_t + pitch / sqrt(2)` (triangle-inequality proof: any orthogonal or diagonal edge violating a pad must have at least one endpoint within `req_t + pitch/2` or `req_t + pitch/sqrt(2)`). In `astar.rs:L1452-L1501`, `static_flags[nidx]` is **already in L1 cache** (`L1459`). If `((static_flags[item_idx] | static_flags[nidx]) & PAD_EDGE_NEARBY) == 0`, skip BVH in **1 ALU op**; otherwise query the already-built `self.pad_trees[c.l]` (`grid.rs:L411`) with exact `segment_to_pad_distance_nm` (skipping `other.net == Some(active_net)`). This fixes **both** pad orthogonal sagitta (`drum_sequencer_riser` `5.00 µm` edge) **and** small-pad diagonal tunneling (`r_pad + half_t + clr <= pitch/sqrt(2)`) **and** per-net wide/narrow pad overrides in one unified mechanism!
  - `0x80` (`FIXED_EDGE_NEARBY`): Stamped only when `!fixed_copper.is_empty()` on cells within `req_t + pitch/2` of fixed tracks/vias, guarding lazy exact queries against a tiny per-layer fixed-copper `AabbTree` (which also upgrades `FixedCopperObstacles::is_stub_clear_of_fixed`, `seed.rs:L186-L223`, from `O(|fixed|)` linear scan to `O(log |fixed|)`). Optional bonus: extending `0x80` to `req_t + pitch/sqrt(2)` lets `FixedCopperObstacles` drop `occ_slash`/`occ_bslash`, **saving `-4 B/cell` (`-7.14 MiB` on `combined_unit`)** when seeded!
- **Measured BVH-query trigger rate on actual fixtures (`unblocked` 3D cells carrying `PAD_EDGE_NEARBY`):**
  - Default-width threshold (`def_req + pitch/sqrt(2)`): **`3.2%`** on `combined_unit` (`53,865 / 1,678,440`), **`3.0%`** on `drum_sequencer`, **`1.0%–6.6%`** across all 10 fixtures (**`93.4%–99.0%` skipped in O(1)**).
  - Conservative board-max threshold (`max_req + pitch/sqrt(2)`, covering `0.80 mm` power nets): **`8.3%`** on `combined_unit`, **`8.2%`** on `drum_sequencer`, **`1.0%–16.4%`** across all 10 fixtures (**`83.6%–99.0%` skipped in O(1)**; can be kept at the `3.0%–3.2%` rate for default nets by checking `max_req` only when `active_w > base_w`).
- **Memory Summary:** **`+0 B/cell`** (`PadObstacleGrid` stays `7.14 MiB`, `GridEngine` stays `66.07–83.92 MiB`, or `76.78 MiB` seeded if `occ_slash`/`occ_bslash` are retired).

| Option | Extra Memory (`combined_unit`) | `PadObstacleGrid` (`combined_unit`, cap `64 MiB`) | Fixes Ortho Sagitta (Static / Pad / Fixed)? | Fixes Small-Pad Diag Tunneling? | Over-Blocks Straight Channels? | A\* Hot-Loop Cost |
|---|---|---|---|---|---|---|
| **(a) Edge arrays (`u16`)** | `+8` to `+12 B/c` (`+14.3` to `+21.4 MiB`) | `21.43 MiB` (`33.5%`) | Yes / Yes / Yes | Yes | No | `O(1)` (extra cache misses + 5–8× init/override stamp) |
| **(b) Pure lazy BVH** | `+0 B/c` (`< 0.1 MiB` BVH) | `7.14 MiB` (`11.2%`) | Yes / Yes / Yes | Yes | No | **High** (BVH traversal on 100% of A\* steps) |
| **(c) Sagitta inflation** | `+0 B/c` | `7.14 MiB` (`11.2%`) | Partial (fails keepouts `< pitch/2`) | **No** | **Yes** (`+25–125 µm`) | `O(1)` |
| **(d) Hybrid (`static_flags` bits + guarded BVH)** | **`+0 B/c`** (`-7.14 MiB` seeded optional) | **`7.14 MiB` (`11.2%`)** | **Yes / Yes / Yes** | **Yes** | **No** | **`O(1)` on 92%–99% of cells; BVH only near pads/fixed** |

---

## Section 2: Narrow-Net Scaling (`base_w` Annular Restamping & Per-Call `Vec<bool>` Masks)

### 2.1 Primary-Source Mechanism Audit

Four interacting sites govern how narrow nets (`effective_trace_width(net) < board.rules.trace_width`) behave in `pcb-router-grid`:

1. **Global minimum `base_w` anchor ([`grid.rs:L509-L523`](../../crates/pcb-router-grid/src/grid.rs#L509-L523)):**
   `GridEngine::new_seeded` sets `base_w = min(board.rules.trace_width, min_net effective_trace_width(net))` and `base_c = min(board.rules.clearance, min_net effective_clearance(Some(net), None))`. Because `Board::effective_clearance(Some(id), None)` (`crates/pcb-core/src/board.rs:L955-L963`) takes `floor.max(net_clr(a)).max(rules.clearance)`, `base_c` can **never** drop below `board.rules.clearance`. However, `Board::effective_trace_width(id)` (`board.rs:L903-L907`) returns `net.trace_width.unwrap_or(rules.trace_width)`, so **a single narrow net** drags `base_w` down for the entire board.
2. **Quadratic annular restamping ([`grid.rs:L749-L752`](../../crates/pcb-router-grid/src/grid.rs#L749-L752), [`L1104-L1174`](../../crates/pcb-router-grid/src/grid.rs#L1104-L1174), [`astar.rs:L454-L465, L484-L519, L546-L569`](../../crates/pcb-router-grid/src/astar.rs#L454-L569)):**
   Every net with `r.trace_width > self.base_w || r.clearance > self.base_c` satisfies `exceeds_base_rule(rule_idx) == true`. In every PathFinder iteration, each such net invokes `apply_annular_net_deltas` + `rollback_annular_net_deltas` **twice** (routing pass `astar.rs:L486` + convergence pass `astar.rs:L550`), or **three times** when an observer requests events (`astar.rs:L456`). Inside `apply_annular_net_deltas`, it loops over all `N - 1` other routed nets and calls `collect_route_halo_cells` whenever `!pairwise_annuli[other.rule_idx][active_rule_idx].is_empty`.
   - **Critical amplifier at [`grid.rs:L240`](../../crates/pcb-router-grid/src/grid.rs#L240):**
     `let is_empty = table.is_empty() && req_tt <= a.r_tt + 1e-6 && req_tv <= a.r_tv + 1e-6;`
     Whenever `active_w > base_w`, `req_tt - a.r_tt = (active_w - base_w) / 2 > 1e-6`, forcing `ann.is_empty == false` **even when `ann.table` has zero discrete lattice offsets**! Thus `collect_route_halo_cells` still executes for every `(other, active)` pair, iterating `other.track_cells`, `diag_slash_cells`, `diag_bslash_cells`, `vias`, `stub_segments`, and `seeded_vias`, and calling `sort_unstable` + `dedup` on 4 vectors.
3. **Per-call `PadObstacleGrid` `Vec<bool>` allocation ([`obstacles.rs:L283-L358`, line `L306`](../../crates/pcb-router-grid/src/obstacles.rs#L306)):**
   Anchored on `board.rules.trace_width` (not `base_w`!). For every `route_net` call on a net with `active_trace_w < board.rules.trace_width`, `begin_net` allocates a fresh `vec![false; geom.total_cells()]` (`1 B/cell`), re-rasterizes **every** foreign pad on the board into it, and drops the allocation when `route_net` returns (`astar.rs:L679-L696`).
4. **Per-call `FixedCopperObstacles` 3× `Vec<bool>` allocation ([`seed.rs:L271-L277`](../../crates/pcb-router-grid/src/seed.rs#L271-L277)):**
   Also anchored on `board.rules.trace_width`. Whenever `!fixed_copper.is_empty()` (active in `PourPipeline` after `Plane Fanout` and during pour recovery) and `active_w < board.rules.trace_width`, every `route_net` call allocates **three** full-grid `Vec<bool>` masks (`track`, `slash`, `bslash` = `3 B/cell`), re-rasterizes every foreign fixed track and via, and drops them on return.

### 2.2 Inventory of All 10 `fixtures/kicad/` Boards

Inspection of `fixtures/kicad/manifest.json` (`L1-L92`) and all 9 sibling `.kicad_pro` files confirms `0` `manifest.json` `rules.nets` overrides; all per-net rules come from `.kicad_pro` netclasses (`Default`, `Power`, `PowerInput`), all of which have `track_width >= Default (0.250 mm)` and `clearance = 0.200 mm` (inherited from `Default`).

#### Table 2.1: Net Trace-Width Distribution, `base_w` Resolution, Annular Triggers, and Transient Mask Sizes

| Fixture | Total / Routable Nets | `rules.trace_width` / `min_trace_width` (`mm`) | `.kicad_pro` Netclasses (`mm`) | Distribution `(width, clr): count` | Resolved `base_w` (`mm`) | Narrow Nets (`< rules.tw`) | Nets Triggering `exceeds_base` (Current) | `Vec<bool>` Mask Size: `Pad` (`1×`) / `Fixed` (`3×`) / Combined (`4×`) |
|---|---:|---|---|---|---:|---:|---:|---:|
| `combined_unit` | `312` / `312` | `0.250` / `0.127` | `Default(0.25)`, `Power(0.5)`, `PowerInput(0.8)` | `0.25: 296`, `0.50: 12`, `0.80: 4` | `0.250` | **`0`** | `16` (`5.1%`) | `1.79` / `5.36` / **`7.14 MiB`** (`1,872,292 B` ×4) |
| `drum_sequencer` | `188` / `188` | `0.250` / `0.127` | `Default(0.25)`, `Power(0.5)`, `PowerInput(0.8)` | `0.25: 182`, `0.50: 2`, `0.80: 4` | `0.250` | **`0`** | `6` (`3.2%`) | `0.56` / `1.69` / **`2.25 MiB`** (`590,612 B` ×4) |
| `fm_drum` | `93` / `93` | `0.250` / `0.127` | `Default(0.25)`, `Power(0.5)`, `PowerInput(0.8)` | `0.25: 87`, `0.50: 2`, `0.80: 4` | `0.250` | **`0`** | `6` (`6.5%`) | `0.26` / `0.78` / **`1.04 MiB`** (`273,656 B` ×4) |
| `output_mixer_2` | `52` / `52` | `0.250` / `0.127` | `Default(0.25)`, `Power(0.5)`, `PowerInput(0.8)` | `0.25: 44`, `0.50: 4`, `0.80: 4` | `0.250` | **`0`** | `8` (`15.4%`) | `0.19` / `0.58` / **`0.78 MiB`** (`203,510 B` ×4) |
| `kick_drum` | `52` / `52` | `0.250` / `0.127` | `Default(0.25)`, `Power(0.5)`, `PowerInput(0.8)` | `0.25: 46`, `0.50: 2`, `0.80: 4` | `0.250` | **`0`** | `6` (`11.5%`) | `0.16` / `0.48` / **`0.64 MiB`** (`168,870 B` ×4) |
| `snare_drum` | `64` / `64` | `0.250` / `0.127` | `Default(0.25)`, `Power(0.5)`, `PowerInput(0.8)` | `0.25: 58`, `0.50: 2`, `0.80: 4` | `0.250` | **`0`** | `6` (`9.4%`) | `0.16` / `0.48` / **`0.64 MiB`** (`168,870 B` ×4) |
| `hi_hat` | `70` / `70` | `0.250` / `0.127` | `Default(0.25)`, `Power(0.5)`, `PowerInput(0.8)` | `0.25: 64`, `0.50: 2`, `0.80: 4` | `0.250` | **`0`** | `6` (`8.6%`) | `0.13` / `0.38` / **`0.51 MiB`** (`133,364 B` ×4) |
| `envelope_follower` | `48` / `48` | `0.250` / `0.127` | `Default(0.25)`, `Power(0.3)`, `PowerInput(0.4)` | `0.25: 41`, `0.30: 3`, `0.40: 4` | `0.250` | **`0`** | `7` (`14.6%`) | `0.10` / `0.30` / **`0.40 MiB`** (`104,786 B` ×4) |
| `drum_sequencer_riser` | `11` / `11` | `0.250` / `0.127` | `Default(0.25)`, `Power(0.5)` | `0.25: 10`, `0.50: 1` | `0.250` | **`0`** | `1` (`9.1%`) | `0.08` / `0.25` / **`0.33 MiB`** (`87,024 B` ×4) |
| `sample_breakout` | `3` / `3` | `0.250` / `None` | *(no `.kicad_pro`; `Default`)* | `0.25: 3` | `0.250` | **`0`** | `0` (`0.0%`) | `0.01` / `0.04` / **`0.05 MiB`** (`12,610 B` ×4) |

#### Quantifying the Scaling Cliff When Even 1 Narrow Net Is Added

Because all 9 `.kicad_pro` boards set `min_track_width = 0.127 mm` (`5 mil`) and ADR-0014 explicitly supports narrow netclasses (`rules.nets` / `.kicad_pro`), adding a single narrow net (`K = 1`) on `combined_unit` (`N = 312`, `W = 16` wide) or `drum_sequencer` (`N = 188`, `W = 6` wide) triggers two compounding regressions:

1. **Quadratic `apply_annular_net_deltas` cliff:**
   - `base_w` drops from `0.250 mm` to `w_narrow` (`0.200`, `0.150`, `0.127`, or `0.100 mm`).
   - On `combined_unit`, `exceeds_base` jumps from `16` (`5.1%`) to **`311` (`99.7%`)**; per-iteration `collect_route_halo_cells` invocations jump from `2 × 16 × 311 = 9,952` to **`2 × 311 × 311 = 193,442` (19.4×)** without an observer (`290,163` with an observer).
   - On `drum_sequencer`, `exceeds_base` jumps from `6` (`3.2%`) to **`187` (`99.5%`)**; per-iteration calls jump from `2 × 6 × 187 = 2,244` to **`2 × 187 × 187 = 69,938` (31.2×)**.
   - **Discrete vs. continuous halo counts at `pitch = 250 µm` (`default = 0.250 mm`, `clr = 0.200 mm`, `via_d = 0.600 mm`):**
     - `base_w = 0.200 mm`: `tt = [425.0, 450.0) µm -> 0` offsets, `vt = [600.0, 625.0) µm -> 0` offsets, yet **`ann.is_empty == false`** (`grid.rs:L240`).
     - `base_w = 0.127 mm`: `tt = [388.5, 450.0) µm -> 0` offsets, `vt = [563.5, 625.0) µm -> 0` offsets, yet **`ann.is_empty == false`**.
     - `base_w = 0.100 mm`: `tt = [375.0, 450.0) µm -> 0` offsets, `vt = [550.0, 625.0) µm -> 8` offsets (`diag_vt = 8`, crossing `sqrt(5)*250 = 559.0 µm`) -> stamps & rolls back `8` cells per via of every foreign routed net!
2. **Per-`route_net` `Vec<bool>` allocation & full-board pad/fixed-copper re-rasterization:**
   - Each `route_net` call on a narrow net allocates, zero-fills, stamps, and frees `1.79 MiB` (`PadObstacleGrid`, scanning all `1,399` pads) + `5.36 MiB` (`FixedCopperObstacles`, scanning all fixed tracks/vias) = **`7.14 MiB/call`** on `combined_unit` (`2.25 MiB/call` on `drum_sequencer`).
   - Across `K = 10` narrow nets ripped up over `I = 5` PathFinder iterations (`50` calls), `combined_unit` churns **`357.1 MiB`** of transient heap allocations and performs `~69,950` full pad rasterizations.

### 2.3 Comparison of Alternative Designs

Let `N` = routable nets, `W` = wide/high-clearance nets (`w > anchor_w || c > base_c`), `K` = narrow nets (`w < anchor_w`), `L` = average cells per routed net, `G = total_cells`, `P` = board pads, `F` = fixed copper features.

#### A. Fixing `base_w` Annular Restamping (`grid.rs:L509-L523, L240, L1104-L1174`)

| Design | Correctness | Extra Permanent Memory | Per-Iteration Complexity | Pros / Trade-offs |
|---|---|---|---|---|
| **Status quo (`base_w = min_w`)** | Exact | `0 B/cell` | `O((N - K) * N * L)` whenever `K >= 1` (`19.4×–31.2×` cliff at `K = 1`) | Simple, but 1 narrow net degrades every default net on the board to `O(N^2 * L)` |
| **A1. Modal/default `base_w` + `anchor \ core` subtraction for `K` narrow nets only + split `table_is_empty` guard** | **100% Exact** (must deduplicate per-net `anchor(A) \ core(A,B)` before subtracting `-1` so multi-cell self-overlap never under-counts) | `0 B/cell` (`O(R^2)` halo tables) | **`O((W + K) * N * L)`** (`18.3×` fewer pairs than status quo at `K=1, W=16, N=312`; `O(W * N * L)` when `K=0`) | Zero overhead on all `N - W - K` default nets; handles arbitrary `K` narrow nets with exact DRC fidelity; split `table_is_empty` skips cell loops when only stubs need checking |
| **A2. Modal/default `base_w` + lazy exact conflict confirmation for `K` narrow nets** (mirrors `necked_stub_conflicts_with_routes`, `grid.rs:L1200-L1262`) | **Exact** for convergence/DRC (`has_conflict` / `collect_route_conflicts`); conservative soft A\* penalty only in `[req_exact, r_anchor)` (which has **0 discrete offsets** for `0.127–0.250 mm` at `250 µm` pitch) | `0 B/cell` | **`O(W * N * L)`** + lazy exact checks only on congested narrow-net cells (`O(1)` when `occ == 0`) | Simplest code path; completely eliminates `O(N * L)` stamping for narrow nets too; slight soft-penalty conservatism in A\* only if `w_narrow` crosses a lattice shell (`<= 0.100 mm` at `250 µm` pitch) |
| **A3. Separate narrow-net occupancy grid** | Exact | **`+8 B/cell`** (`+14.28 MiB` on `combined_unit`) | `O(N * L)` | Wastes `8 B/cell` on boards with `K = 0` or small `K`; unnecessary when A1/A2 achieve `0 B/cell` |

#### B. Eliminating Per-Call `Vec<bool>` Mask Allocations (`obstacles.rs:L306`, `seed.rs:L272-L277`)

| Design | Correctness | Extra Memory (`combined_unit`) | Per-`route_net` Cost (Narrow Net) | Pros / Trade-offs |
|---|---|---|---|---|
| **Status quo (per-call `vec![false; G]`)** | Exact | `0 B` permanent; **`1.79 MiB` (`Pad`) + `5.36 MiB` (`Fixed`) = `7.14 MiB` transient per call** | `O(G)` alloc + zero-fill + `O(P + F)` full-board rasterization + free | Thrashing allocator & L3 cache on every narrow-net ripup |
| **B1. Lazily allocated reusable bitpacked `Vec<u8>` scratch + dirty-index reset** | Exact | **`0 B`** when `K = 0`; **`1.79 MiB`** (`1 B/c`) for `Pad` + **`1.79 MiB`** (`1 B/c`, packing `track/slash/bslash` into 3 bits) for `Fixed` when `K >= 1` | `0` allocs; `O(|stamped|)` reset instead of `O(G)` `memset`; still `O(P + F)` rasterization unless cached by `rule_idx` | Trivial drop-in refactor; caching per narrow `(w, c)` rule class eliminates repeated `O(P + F)` rasterization across ripups (only unstamp/restamp active net's own pads) |
| **B2. Monotonicity-filtered lazy exact BVH check** (mirrors `is_track_cell_statically_blocked`, `grid.rs:L795-L830`) | **Exact** whenever `active_half_t + active_clr <= base_half_t + base_clr` (`occ == 0 => false` in `O(1)`); falls back to positive outer ring only if higher `active_clr` outweighs narrower `active_w` | **`0 B/cell`** permanent & transient (reuses `pad_trees` + Section 1 fixed-copper BVH) | **`O(0)` setup** (no `O(P + F)` scan, no `O(G)` alloc!); BVH queried **only** on cells where `pad_occ_track > 0` or `fixed.occ_track > 0` | Synergizes directly with Section 1 Option (d): eliminates both per-call `Vec<bool>` masks **and** full-board pad/fixed-copper re-rasterization while adding `0 B/cell` |

### 2.4 Recommended Combined Architecture

Combining **Section 1 Option (d)** + **Section 2 A1 (or A2) + B2**:
1. **Static edges (`static_flags` bits `0x10`, `0x20`):** `0 B/cell`, `O(1)` exact orthogonal board-edge/cutout/keepout checking (fixes all `34` live `Power`-net keepout sagitta violations).
2. **Pad & fixed-copper edges (`static_flags` bits `0x40`, `0x80` + existing `pad_trees` + new fixed-copper `AabbTree`):** `0 B/cell`, fixes both pad/fixed orthogonal sagitta (`drum_sequencer_riser` `5.00 µm` + `3,160` ref-copper edge pairs) and small-pad diagonal tunneling while bypassing BVH on `91.7%–99.0%` of unblocked cells.
3. **Modal/default `base_w` + split `PairwiseAnnulusHalos::table_is_empty`:** Keeps `exceeds_base` at `W` (`0–16` nets) even if narrow nets exist, preventing the `19.4×–31.2×` `O(N^2 * L)` annular restamping cliff.
4. **Monotonicity-filtered lazy BVH (or cached reusable bitpacked `Vec<u8>`) for narrow nets:** Eliminates the `7.14 MiB/call` `Vec<bool>` allocation churn in `obstacles.rs:L306` and `seed.rs:L272-L277` at `0 B/cell` permanent cost.
