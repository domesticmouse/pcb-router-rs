# Research: Why Both Routers Over-Bias `B.Cu` on Dense 2-Layer Boards (`GP-004`)

- **Tracking issue:** [#406](https://github.com/domesticmouse/pcb-router-rs/issues/406) (parent map [#403](https://github.com/domesticmouse/pcb-router-rs/issues/403), feeds decision ticket [#407](https://github.com/domesticmouse/pcb-router-rs/issues/407))
- **Primary sources inspected:**
  - [`docs/reviews/2027-01-01-kicad-export-review.md`](../reviews/2027-01-01-kicad-export-review.md)
  - [`docs/adr/0008-two-layer-pour-routing-and-stitching.md`](../adr/0008-two-layer-pour-routing-and-stitching.md), [`docs/adr/0011-pour-aware-signal-routing-penalties.md`](../adr/0011-pour-aware-signal-routing-penalties.md), [`docs/adr/0015-shape-based-routing-engine.md`](../adr/0015-shape-based-routing-engine.md)
  - [`crates/pcb-core/src/seed.rs`](../../crates/pcb-core/src/seed.rs) (`penalized_pour_zone_flags`)
  - [`crates/pcb-router-grid/src/lib.rs`](../../crates/pcb-router-grid/src/lib.rs), [`crates/pcb-router-grid/src/pour_penalties.rs`](../../crates/pcb-router-grid/src/pour_penalties.rs), [`crates/pcb-router-grid/src/astar/search.rs`](../../crates/pcb-router-grid/src/astar/search.rs)
  - [`crates/pcb-router-shape/src/engine.rs`](../../crates/pcb-router-shape/src/engine.rs), [`crates/pcb-router-shape/src/pour_penalties.rs`](../../crates/pcb-router-shape/src/pour_penalties.rs), [`crates/pcb-router-shape/src/astar/search.rs`](../../crates/pcb-router-shape/src/astar/search.rs), [`crates/pcb-router-shape/src/astar/expand.rs`](../../crates/pcb-router-shape/src/astar/expand.rs), [`crates/pcb-router-shape/src/post_opt/via_min.rs`](../../crates/pcb-router-shape/src/post_opt/via_min.rs)
  - [`crates/pcb-drc/src/lib.rs`](../../crates/pcb-drc/src/lib.rs), [`crates/pcb-harness/src/fixtures.rs`](../../crates/pcb-harness/src/fixtures.rs), [`fixtures/kicad/manifest.json`](../../fixtures/kicad/manifest.json)
  - Real-world 2-layer fixtures in [`fixtures/kicad/`](../../fixtures/kicad/) (`envelope_follower`, `hi_hat`, `fm_drum`, `kick_drum`, `snare_drum`, `output_mixer_2`, `drum_sequencer`, `drum_sequencer_riser`, `sample_breakout`)

---

## Executive Summary

1. **Key factual correction to the review framing:** [`docs/reviews/2027-01-01-kicad-export-review.md`](../reviews/2027-01-01-kicad-export-review.md) assumed SMD components sit on `F.Cu` and short `F.Cu` routes drop to `B.Cu`. Primary-source inspection of [`fixtures/kicad/`](../../fixtures/kicad/) shows the exact opposite: on all **7 dense 2-layer Eurorack fixtures** (`envelope_follower`, `hi_hat`, `fm_drum`, `kick_drum`, `snare_drum`, `output_mixer_2`, `drum_sequencer`), **100% of Surface-Mount Pads (SMD) sit on `B.Cu`** (`128–620` SMD pads on `B.Cu`, **`0` on `F.Cu`**; `F.Cu` carries only front-panel **Through-Hole Pads (THT)**).
2. **Root cause of `B.Cu` over-bias (four compounding mechanisms):**
   - **ADR-0011 Case 3 (`penalized_pour_zone_flags`) intentionally penalizes `F.Cu` (`+40%`) and leaves `B.Cu` unpenalized (`0%`)** because `F.Cu` has the fewest **Surface-Mount Pads (SMD)** (`0` vs. `128–620`).
   - **Hardcoded H/V preferred-direction bias (`+15%`) is misaligned with tall Eurorack aspect ratios:** both routers prefer horizontal on `F.Cu` (`+15%` vertical penalty) and vertical on `B.Cu` (`+15%` horizontal penalty). Because these boards are `2.2×–3.6×` taller than wide (`30×108 mm`, `38.3×108 mm`, `48.5×108 mm`), vertical runs dominate — making `F.Cu` cost **`1.55×`** per millimeter vertically vs. **`1.00×`** on `B.Cu` (and **`1.40×` vs. `1.15×`** horizontally, **`1.40×` vs. `1.00×`** diagonally). **Every direction is strictly cheaper on `B.Cu` than on `F.Cu`.**
   - **SMD-pad origin on `B.Cu` + `2.25 mm` Through-Via cost:** SMD-to-SMD nets (`38–62%` of routable non-`GND` nets) pay `2 × 2.25 mm = 4.50 mm` plus `+40%–55%` to hop to `F.Cu`. Even THT-to-THT and mixed `SMD_B + THT` nets (`38–62%` of nets) choose `B.Cu` because `F.Cu` is `+40%–55%` more expensive per millimeter.
   - **Post-route via-pair promotion in `ShapeRouter`** ([`post_opt/via_min.rs`](../../crates/pcb-router-shape/src/post_opt/via_min.rs)) uses the same cost model and actively promotes `F.Cu` bridges back onto `B.Cu`.
3. **Resulting layer skew & `GP-004` trigger:** Both routers place **`66.3%–82.4%`** of total wirelength on `B.Cu` (vs. **`51.5%–56.3%`** in the KiCad reference). Because `B.Cu` already loses substantial pour area to SMD pads before routing begins, concentrating `371–477 mm` (`hi_hat`) or `55–92 mm` (`envelope_follower`) of extra copper onto `B.Cu` pushes `B.Cu`'s **Filled Copper Zone** fill ratio below `/emc`'s `60%` `GP-004` threshold (`55–58%` on `envelope_follower`, `52–53%` on `hi_hat`) while lifting `F.Cu` to `76–79%`.
4. **Core EMC trade-off for [#407](https://github.com/domesticmouse/pcb-router-rs/issues/407):** ADR-0011's asymmetric penalty is the primary reason `grid-pathfinder` cut `GP-001` ground-plane crossing errors by **`-65%`** (`124 → 43`) and `shape-pathfinder` cut them by **`-37%`** (`124 → 78`). Naively removing `pour_cross_cost` or equalizing `F.Cu`/`B.Cu` will lift `B.Cu` fill above `60%` on `envelope_follower` but risks regressing `GP-001` by fragmenting the clean `F.Cu` **Reference Plane**.

---

## 1. How `penalized_pour_zone_flags` Classifies 2-Layer Fixtures

[`pcb_core::penalized_pour_zone_flags`](../../crates/pcb-core/src/seed.rs#L360-L437) implements ADR-0011's three-case reference-layer selection:

1. **Case 1 (dedicated `Power` layer):** If a net has any **Zone Outline** on a `LayerRole::Power` layer, none of its zones are penalized (`false`).
2. **Case 2 (partial-layer pour):** Else if the net's `Signal`/`Mixed` **Zone Outlines** do not cover every `Signal`/`Mixed` layer, all of its `Signal`/`Mixed` zones are penalized (`true`).
3. **Case 3 (all-layer pour):** Else (covers all `Signal`/`Mixed` layers), only its **Zone Outlines** on the single `Signal`/`Mixed` layer with the **fewest Surface-Mount Pads (SMD)** — tie-breaking toward `B.Cu`, then bottom-most stackup index — are penalized:

```rust
// crates/pcb-core/src/seed.rs:381-384
let best_ref_layer_id = routable_layers
    .iter()
    .min_by_key(|&&(li, _lid, smd_count, is_b_cu)| (smd_count, !is_b_cu, Reverse(li)))
    .map(|&(_, lid, _, _)| lid);
```

### Actual Fixture Stackup, SMD Distribution, and Classification

Inspecting the raw `.kicad_pcb` files in [`fixtures/kicad/`](../../fixtures/kicad/) yields:

| Fixture | Dimensions (W×H mm) | Layers (`Role`) | SMD `F.Cu` | SMD `B.Cu` | THT | `GND` **Zone Outlines** | ADR-0011 Case | Penalized Layer |
|---|---:|---|---:|---:|---:|---|---|---|
| `envelope_follower` | `30.0 × 108.0` (1:3.6) | `F.Cu`, `B.Cu` (`Signal`) | `0` | **`128`** | `74` | `F.Cu` + `B.Cu` | Case 3 | **`F.Cu`** |
| `hi_hat` | `38.3 × 108.0` (1:2.8) | `F.Cu`, `B.Cu` (`Signal`) | `0` | **`234`** | `67` | `F.Cu` + `B.Cu` | Case 3 | **`F.Cu`** |
| `fm_drum` | `78.9 × 108.0` (1:1.4) | `F.Cu`, `B.Cu` (`Signal`) | `0` | **`298`** | `88` | `F.Cu` + `B.Cu` | Case 3 | **`F.Cu`** |
| `kick_drum` | `48.5 × 108.0` (1:2.2) | `F.Cu`, `B.Cu` (`Signal`) | `0` | **`160`** | `83` | `F.Cu` + `B.Cu` | Case 3 | **`F.Cu`** |
| `snare_drum` | `48.5 × 108.0` (1:2.2) | `F.Cu`, `B.Cu` (`Signal`) | `0` | **`213`** | `75` | `F.Cu` + `B.Cu` | Case 3 | **`F.Cu`** |
| `output_mixer_2` | `58.6 × 108.0` (1:1.8) | `F.Cu`, `B.Cu` (`Signal`) | `0` | **`142`** | `110` | `F.Cu` + `B.Cu` | Case 3 | **`F.Cu`** |
| `drum_sequencer` | `170.4 × 108.0` (1.6:1) | `F.Cu`, `B.Cu` (`Signal`) | `0` | **`620`** | `166` | `F.Cu` + `B.Cu` | Case 3 | **`F.Cu`** |
| `drum_sequencer_riser` | `97.8 × 27.6` (3.5:1) | `F.Cu`, `B.Cu` (`Signal`) | `0` | `0` | `30` | `F.Cu` + `B.Cu` | Case 3 (tie) | `B.Cu` |
| `sample_breakout` | small smoke | `F.Cu`, `B.Cu` (`Signal`) | `4` | `0` | `2` | `B.Cu` only | Case 2 | `B.Cu` |
| `combined_unit` *(4L)* | `270.0 × 108.0` | `F.Cu`, `In1.Cu` (`Power`), `In2.Cu`, `B.Cu` | `0` | `1,029` | `368` | All 4 layers | Case 1 | *(none)* |

On every single dense 2-layer SMD fixture, `penalized_pour_zone_flags` classifies **`F.Cu`** as the sole penalized **Reference Plane** (`flags = [true, false]` for the `F.Cu` and `B.Cu` `GND` zones) and leaves **`B.Cu` completely unpenalized**.

This matches ADR-0011's stated design intent: treat the SMD-free layer (`F.Cu`) as the continuous **Reference Plane** and concentrate signal tracks on the component layer (`B.Cu`). However, `/emc`'s `GP-004` rule evaluates **every** ground **Filled Copper Zone** independently (`if fill_ratio < 0.6: emit GP-004`) without distinguishing between the primary **Reference Plane** (`F.Cu`, `76–79%`) and the component-side fill (`B.Cu`, `52–58%`).

---

## 2. Router Cost Models, SMD/THT Access, and Empirical Layer Splits

### 2.1 Cost-Model Comparison (`GridRouter` vs. `ShapeRouter`)

Both routers implement virtually identical normalized cost ratios per millimeter:

| Cost Term | `GridRouter` ([`lib.rs`](../../crates/pcb-router-grid/src/lib.rs#L65-L77), [`astar/search.rs`](../../crates/pcb-router-grid/src/astar/search.rs#L224-L246)) | `ShapeRouter` ([`engine.rs`](../../crates/pcb-router-shape/src/engine.rs#L91-L108), [`astar/search.rs`](../../crates/pcb-router-shape/src/astar/search.rs#L133-L212)) | Normalized Equivalent |
|---|---|---|---|
| Base length | `ortho_cost = 100` (`pitch = 0.25 mm`), `diag_cost = 141` | `1.0 × octilinear_distance_nm` | `1.00× / mm` |
| **Through-Via** | `via_cost = 900` | `via_cost = Nm::from_um(2250)` | **`2.25 mm`** per via |
| Bend | `bend_cost = 20` | `bend_cost = Nm::from_um(50)` | `0.05 mm` |
| Pour crossing (`F.Cu` only) | `pour_cross_cost = 40` ortho / `56` diag | `pour_cross_cost_factor = 0.40` | **`+0.40× / mm`** on `F.Cu`, `0` on `B.Cu` |
| Preferred-direction bias | `layer_bias_cost = 15` (`F.Cu` = H, `B.Cu` = V) | `layer_bias_factor = 0.15` (`F.Cu` = H, `B.Cu` = V) | **`+0.15× / mm`** off-axis |
| A\* heuristic weight | `w = 1.0` (exact admissible) | `w = 1.15` (weighted A\*) | — |
| Post-opt via promotion | None | [`post_opt/via_min.rs`](../../crates/pcb-router-shape/src/post_opt/via_min.rs#L160-L220) (uses same cost model) | Promotes `F.Cu` bridges back to `B.Cu` |

### 2.2 Effective Per-Millimeter Cost Matrix on Tall 2-Layer Eurorack Boards

Combining `pour_cross_cost` (`+40%` on `F.Cu`) with hardcoded H/V `layer_bias` (`F.Cu` = horizontal, `B.Cu` = vertical) produces a strictly dominated cost matrix:

| Segment Direction | Cost on `F.Cu` | Cost on `B.Cu` | `F.Cu / B.Cu` Ratio |
|---|---:|---:|---:|
| **Vertical** *(dominant on 1:2.2 to 1:3.6 boards)* | **`1.55×`** | **`1.00×`** | **`1.55×` more expensive on `F.Cu`** |
| **Diagonal (45°)** | **`1.40×`** | **`1.00×`** | **`1.40×` more expensive on `F.Cu`** |
| **Horizontal** | **`1.40×`** | **`1.15×`** | **`1.22×` more expensive on `F.Cu`** |

Even on a **horizontal** run (the direction `F.Cu` is supposed to prefer), `pour_cross_cost` (`+40%`) overwhelms `layer_bias` (`+15%`), so `B.Cu` (`1.15×`) still beats `F.Cu` (`1.40×`). There is **no orientation** in which `F.Cu` is cheaper than `B.Cu`.

### 2.3 Net Pad-Type Composition (SMD vs. THT Access)

Routing a net onto `F.Cu` also interacts with pad accessibility:

| Fixture | Routable Non-`GND` Nets | `SMD_B`-Only (needs 2 vias for `F.Cu`) | Mixed `SMD_B + THT` (needs 1 via for `F.Cu`) | `THT`-Only (0 vias for `F.Cu`) |
|---|---:|---:|---:|---:|
| `envelope_follower` | `47` | `18` (38.3%) | `27` (57.4%) | `2` (4.3%) |
| `hi_hat` | `69` | `43` (62.3%) | `25` (36.2%) | `1` (1.4%) |
| `fm_drum` | `92` | `53` (57.6%) | `39` (42.4%) | `0` (0.0%) |
| `kick_drum` | `51` | `22` (43.1%) | `28` (54.9%) | `1` (2.0%) |
| `snare_drum` | `63` | `34` (54.0%) | `28` (44.4%) | `1` (1.6%) |

- For **`SMD_B`-only nets**, moving a trace onto `F.Cu` pays `4.50 mm` (2 vias) + `+40%–55%` on the `F.Cu` length, so A\* will accept a `B.Cu` detour of `5–10 mm` before switching layers.
- For **mixed `SMD_B + THT` nets** (`36–57%` of all nets), the THT pad is a free inter-layer transition ([`GridRouter`](../../crates/pcb-router-grid/src/astar/search.rs#L330-L395) and [`ShapeRouter`](../../crates/pcb-router-shape/src/astar/search.rs#L118-L127)), so only `1` via (`2.25 mm`) — or `0` vias for THT-to-THT branches — is needed to route on `F.Cu`. Yet the `+40%–55%` `F.Cu` surcharge drives even THT-to-THT branches onto `B.Cu`.

### 2.4 Empirical `F.Cu` vs. `B.Cu` Wirelength Breakdown

Measured directly from [`fixtures/kicad/`](../../fixtures/kicad/) and freshly exported solutions (`cargo run --release -p pcb-bench -- --no-scenarios --no-svg --export-kicad ... --export-kicad-fills`):

| Fixture | Variant | `F.Cu` Length (%) | `B.Cu` Length (%) | `B.Cu` Vertical / Horiz / Diag (mm) | Vias | Fill `F.Cu` / `B.Cu` *(review)* |
|---|---|---:|---:|---|---:|---|
| `envelope_follower` | `reference` | `898.2 mm` (47.2%) | `1005.0 mm` (52.8%) | `499.0 V / 192.2 H / 313.8 D` | `133` | `65% / 60%` |
| `envelope_follower` | `grid-pathfinder` | `348.6 mm` (**24.7%**) | `1060.2 mm` (**75.3%**) | `577.2 V / 112.8 H / 370.2 D` | `126` | `79% / 55%` *(GP-004)* |
| `envelope_follower` | `shape-pathfinder` | `557.0 mm` (**33.7%**) | `1096.6 mm` (**66.3%**) | `600.2 V / 134.0 H / 362.4 D` | `126` | `76% / 58%` *(GP-004)* |
| `hi_hat` | `reference` | `990.1 mm` (47.7%) | `1087.7 mm` (52.3%) | `469.8 V / 189.9 H / 427.9 D` | `231` | `66% / 58%` *(GP-004)* |
| `hi_hat` | `grid-pathfinder` | `525.5 mm` (**26.5%**) | `1458.6 mm` (**73.5%**) | `713.2 V / 196.2 H / 549.1 D` | `210` | `79% / 52%` *(GP-004)* |
| `hi_hat` | `shape-pathfinder` | `714.6 mm` (**31.3%**) | `1565.1 mm` (**68.7%**) | `689.2 V / 240.4 H / 635.6 D` | `167` | `77% / 53%` *(GP-004)* |
| `fm_drum` | `reference` | `1439.3 mm` (46.4%) | `1664.8 mm` (53.6%) | `664.9 V / 326.6 H / 673.3 D` | `306` | `79% / 74%` |
| `fm_drum` | `grid-pathfinder` | `732.1 mm` (**24.5%**) | `2260.5 mm` (**75.5%**) | `705.2 V / 597.5 H / 957.8 D` | `272` | `86% / 69%` |
| `fm_drum` | `shape-pathfinder` | `1006.1 mm` (**30.5%**) | `2293.4 mm` (**69.5%**) | `702.1 V / 612.9 H / 978.5 D` | `199` | `85% / 72%` |
| `kick_drum` | `reference` | `665.5 mm` (43.7%) | `859.0 mm` (56.3%) | `369.1 V / 154.6 H / 335.3 D` | `136` | `80% / 73%` |
| `kick_drum` | `grid-pathfinder` | `265.3 mm` (**17.6%**) | `1240.2 mm` (**82.4%**) | `522.0 V / 222.5 H / 495.7 D` | `126` | `86% / 67%` |
| `kick_drum` | `shape-pathfinder` | `407.0 mm` (**24.4%**) | `1260.2 mm` (**75.6%**) | `509.6 V / 284.4 H / 466.2 D` | `74` | `86% / 70%` |
| `snare_drum` | `reference` | `874.7 mm` (48.5%) | `929.6 mm` (51.5%) | `400.3 V / 154.0 H / 375.3 D` | `182` | `76% / 72%` |
| `snare_drum` | `grid-pathfinder` | `381.3 mm` (**22.1%**) | `1345.5 mm` (**77.9%**) | `534.8 V / 291.8 H / 519.0 D` | `127` | `86% / 64%` |
| `snare_drum` | `shape-pathfinder` | `496.1 mm` (**25.3%**) | `1461.8 mm` (**74.7%**) | `544.4 V / 291.4 H / 625.9 D` | `104` | `85% / 66%` |

**Why `grid-pathfinder` is even more `B.Cu`-skewed than `shape-pathfinder` (`73.5–82.4%` vs. `66.3–75.6%`):**
1. `GridRouter` runs exact admissible A\* (`w = 1.0`), so it exhaustively finds long `B.Cu` detours whenever the detour is cheaper than `via_cost + 0.40 × L`.
2. `ShapeRouter` runs weighted A\* (`w = 1.15`) over sparse escape rails and a `2.0 mm` Steiner lattice, so when dense `B.Cu` SMD clusters obstruct direct rails, weighted A\* escapes onto open `F.Cu` slightly sooner — yielding `+1–3%` higher `B.Cu` fill (`58%` vs. `55%` on `envelope_follower`) at the expense of `-2–3%` lower `F.Cu` fill (`76%` vs. `79%`) and more `GP-001` crossings.

Note that **even though both routers achieve `6–26%` shorter total wirelength than `reference`**, they dump **`+55 mm` to `+477 mm` MORE wirelength onto `B.Cu`** than `reference` across all 5 boards.

---

## 3. Feasible Rebalancing Mechanisms & Trade-Offs (Input for [#407](https://github.com/domesticmouse/pcb-router-rs/issues/407))

All candidate mechanisms must preserve `100%` net completion, `0` DRC errors, `fixtures/kicad/manifest.json` wirelength/via/time/heap budgets (`max_via_delta = 0` on `envelope_follower`, `-20` on `hi_hat`, `max_heap_mib = 64/96 MiB` for `ShapeRouter`), and zero inner-loop allocation overhead.

### Option A — Tune `pour_cross_cost` / `pour_cross_cost_factor` Downward on 2-Layer Dual-Pour Boards (e.g., `0.40 → 0.15–0.25`)
- **How it works:** Lower the ADR-0011 pour-crossing surcharge (either globally or specifically for Case 3 dual-sided pours) from `+40%` to `+15%–25%` (`pour_cross_cost = 15..25` in [`GridConfig`](../../crates/pcb-router-grid/src/lib.rs#L73); `pour_cross_cost_factor = 0.15..0.25` in [`ShapeConfig`](../../crates/pcb-router-shape/src/engine.rs#L105)).
- **Runtime / memory cost:** **Zero** (`O(1)`, no new data structures).
- **Pros:** Directly reduces the `1.55×` vs. `1.00×` skew while still keeping `F.Cu` as the preferred **Reference Plane**; restores horizontal `F.Cu` competitiveness (`1.15–1.25×` vs. `1.15×` on `B.Cu`); keeps A\* admissible.
- **Trade-offs / risks:** Static tuning does not distinguish sparse 2-layer boards (`fm_drum`, `kick_drum`, `snare_drum` already have `64–72%` `B.Cu` fill) from ultra-dense narrow boards (`envelope_follower`, `hi_hat`); too small a value will increase `GP-001` crossings on `F.Cu` and may increase vias on `envelope_follower` (tight `max_via_delta = 0` budget: currently `126` vs. ref `133`, leaving only `7` vias of headroom).

### Option B — Aspect-Ratio-Aware Preferred Direction (`layer_prefer_horiz`)
- **How it works:** Instead of hardcoding `F.Cu` = horizontal and `B.Cu` = vertical, orient the preferred direction of the **unpenalized** (SMD) layer vs. the **penalized** (**Reference Plane**) layer — or align the board's long axis (`outline.height() > outline.width()`) with the penalized layer (`F.Cu`) or disable directional bias on penalized 2-layer pours — in [`GridRouter`](../../crates/pcb-router-grid/src/astar/search.rs#L242-L246) and [`ShapeRouter`](../../crates/pcb-router-shape/src/astar/search.rs#L133-L135).
- **Runtime / memory cost:** **Zero** (computed once at engine init).
- **Pros:** Eliminates the accidental double penalty (`+40% + 15% = +55%`) on vertical runs of tall Eurorack panels (`1:2.2–1:3.6`), making `F.Cu` vertical (`1.40×` or `1.20×`) vs. `B.Cu` vertical (`1.15×`) much closer. Encourages long vertical trunks (especially `THT`-connected nets) to use `F.Cu` cleanly rather than weaving through `B.Cu` SMD pads.
- **Trade-offs / risks:** By itself (with `pour_cross_cost = 0.40` unchanged), `F.Cu` vertical (`1.40×`) is still more expensive than `B.Cu` vertical (`1.15×`); best paired with Option A or Option C. Also affects 4-layer boards unless scoped to 2-layer or non-`Power` boards.

### Option C — Static Asymmetric Dual-Layer Pour Penalty (`penalized_pour_zone_flags` → Continuous Weights)
- **How it works:** Evolve [`pcb_core::penalized_pour_zone_flags`](../../crates/pcb-core/src/seed.rs#L360) (or add a companion `pour_zone_penalty_weights(board) -> Vec<f64>`) so Case 3 applies a *smaller* non-zero penalty on the SMD-bearing layer (e.g., `F.Cu = 0.35`, `B.Cu = 0.15`, or scaled by per-layer SMD copper density) rather than `[1.0, 0.0]`, OR flip Case 3 when the SMD layer's baseline open area is already near the `60%` floor.
- **Runtime / memory cost:** **Zero** in hot loop (`PourPenaltyGrid` already stores `zone_index`; `PourPenalties` already stores per-zone metadata).
- **Pros:** Preserves strict ADR-0011 monotonicity and admissibility (`h` stays 100% admissible); automatically reacts to board density (only nudging routing off `B.Cu` on boards where `B.Cu` SMD pad density is high, leaving sparse boards like `fm_drum` untouched).
- **Trade-offs / risks:** Adding a penalty to *both* layers increases total cost of routing everywhere and slightly raises the relative attractiveness of shorter diagonal/detour paths vs. vias; on `B.Cu` where pads already live, penalizing `B.Cu` slightly reduces the effective detour threshold before A\* pays `via_cost` to use `F.Cu`.

### Option D — Dynamic Per-Layer Track-Density / Regional Pour-Crowding Penalty
- **How it works:** Track coarse per-layer routed wirelength (or per-`3 mm`-bin copper density in `CoarseBinGrid` / a downsampled grid in `GridRouter`) across PathFinder iterations and add a mild soft surcharge on a layer once its local/global copper density exceeds a threshold (e.g., `> 60%` of total wirelength or local bin utilization).
- **Runtime / memory cost:** Low (`O(1)` lookup per expansion; ~`1–4 KiB` for a `3 mm` bin table), zero per-pop allocations.
- **Pros:** Self-balancing — lets `B.Cu` absorb short SMD-to-SMD routes up to a target balance, then naturally spills overflow onto `F.Cu` only on congested boards (`envelope_follower`, `hi_hat`).
- **Trade-offs / risks:** Introduces net-ordering sensitivity (earlier nets get `B.Cu`, later nets get `F.Cu`); if updated inside PathFinder iterations, can interact with negotiated congestion stability and complicate `ShapeRouter`'s `post_opt::via_min` cost parity.

### Option E — Re-Evaluate `GP-004` Policy vs. Primary **Reference Plane** Health
- **Observation for [#407](https://github.com/domesticmouse/pcb-router-rs/issues/407):** On `hi_hat`, even the hand-routed KiCad `reference` board has only `58%` `B.Cu` fill (`GP-004` warning) because `234` SMD pads sit on a `38.3 × 108 mm` board. Forcing `B.Cu` fill `>= 60%` on `hi_hat` would require pushing so much routing onto `F.Cu` that `F.Cu` could drop from `79%` down toward `60–65%`, sacrificing the unbroken **Reference Plane** that eliminated `GP-001` errors.
- Therefore, [#407](https://github.com/domesticmouse/pcb-router-rs/issues/407) should decide **both** the routing-balance mechanism (Options A–D) **and** the exact fill-ratio policy: e.g., enforcing a deterministic regression floor in `pcb-drc` / `pcb-harness` (`min_zone_fill_ratio` per layer or worst-layer fill floor per fixture in `fixtures/kicad/manifest.json`) rather than blindly chasing `>= 60%` on boards whose `reference` itself is `< 60%`.

---

## 4. Deterministic Fill-Ratio Regression Metric (Input for [#407](https://github.com/domesticmouse/pcb-router-rs/issues/407))

Currently, [`RouteMetrics`](../../crates/pcb-drc/src/lib.rs#L319-L361) reports `zone_count` and `dead_copper_islands`, but **does not compute poured zone fill ratio**. Adding a deterministic fill-ratio metric is cheap and requires zero new dependencies:

- [`pcb_core::Polygon::signed_area_sq_nm`](../../crates/pcb-core/src/geom.rs#L355) and [`pcb_core::FilledPolygon::area_nm2`](../../crates/pcb-core/src/solution.rs#L241) already exist in `pcb-core`.
- Matching `/kicad`'s `fill_ratio` definition (`filled_area / outline_area` for each non-**Teardrop** **Zone Outline**), `pcb-drc` can compute `min_zone_fill_ratio: Option<f64>` (and/or per-`(net, layer)` fill ratios) in $O(V)$ during `check_drc` (microseconds, zero allocations).
- [`FixtureExpectation`](../../crates/pcb-harness/src/fixtures.rs#L32-L60) and [`fixtures/kicad/manifest.json`](../../fixtures/kicad/manifest.json) can then gate `min_zone_fill_ratio` (with optional per-engine overrides, mirroring `max_wirelength_ratio` and `max_via_delta`) to prevent future `GP-004` regressions deterministically in `cargo test` and `pcb-bench`.
