# Research: Why `ShapeRouter` Triggers ~2× More `GP-001` Crossings Than `GridRouter`

- **Ticket:** [#404](https://github.com/domesticmouse/pcb-router-rs/issues/404) (under map [#403](https://github.com/domesticmouse/pcb-router-rs/issues/403), feeding decision ticket [#405](https://github.com/domesticmouse/pcb-router-rs/issues/405))
- **Context:** [`docs/reviews/2027-01-01-kicad-export-review.md`](../reviews/2027-01-01-kicad-export-review.md) reported `78` `GP-001` errors / `239` warnings for `shape-pathfinder` vs. `43` errors / `123` warnings for `grid-pathfinder` across the 10 KiCad fixtures — most visibly on `combined_unit`, `drum_sequencer`, `hi_hat`, and `kick_drum`.
- **Primary sources inspected:**
  - [`crates/pcb-router-shape/src/pour_penalties.rs`](../../crates/pcb-router-shape/src/pour_penalties.rs), [`crates/pcb-router-shape/src/engine.rs`](../../crates/pcb-router-shape/src/engine.rs), [`crates/pcb-router-shape/src/astar/search.rs`](../../crates/pcb-router-shape/src/astar/search.rs), [`crates/pcb-router-shape/src/astar/expand.rs`](../../crates/pcb-router-shape/src/astar/expand.rs), [`crates/pcb-router-shape/src/congestion.rs`](../../crates/pcb-router-shape/src/congestion.rs)
  - [`crates/pcb-router-shape/src/post_opt.rs`](../../crates/pcb-router-shape/src/post_opt.rs), [`crates/pcb-router-shape/src/post_opt/cleanup.rs`](../../crates/pcb-router-shape/src/post_opt/cleanup.rs), [`crates/pcb-router-shape/src/post_opt/via_min.rs`](../../crates/pcb-router-shape/src/post_opt/via_min.rs), [`crates/pcb-router-shape/src/post_opt/spread.rs`](../../crates/pcb-router-shape/src/post_opt/spread.rs)
  - [`crates/pcb-router-grid/src/lib.rs`](../../crates/pcb-router-grid/src/lib.rs), [`crates/pcb-router-grid/src/pour_penalties.rs`](../../crates/pcb-router-grid/src/pour_penalties.rs), [`crates/pcb-router-grid/src/astar/search.rs`](../../crates/pcb-router-grid/src/astar/search.rs), [`crates/pcb-router-grid/src/emit.rs`](../../crates/pcb-router-grid/src/emit.rs)
  - [`crates/pcb-core/src/seed.rs`](../../crates/pcb-core/src/seed.rs) (`penalized_pour_zone_flags`), [`crates/pcb-drc/src/zones/reference_planes.rs`](../../crates/pcb-drc/src/zones/reference_planes.rs)
  - [ADR-0011](../adr/0011-pour-aware-signal-routing-penalties.md), [ADR-0015](../adr/0015-shape-based-routing-engine.md)
  - Empirical exports of `combined_unit`, `drum_sequencer`, `hi_hat`, and `kick_drum` via `pcb-bench --export-kicad ... --export-kicad-fills` analyzed with `analyze_pcb.py --full` and `analyze_emc.py --pcb`.

---

## Executive Summary

The ~2× `GP-001` gap is **primarily a measurement artifact (~75% of flagged nets, ~85% of `< 80%` errors)** rather than a failure of `ShapeRouter`'s [ADR-0011](../adr/0011-pour-aware-signal-routing-penalties.md) pour-crossing penalties:

1. **Primary cause — Own-THT **Anti-Pad** sampling artifact (dominant):**
   - `ShapeRouter` terminates `209/209` signal **Through-Hole Pads (THT)** on `combined_unit` at exact `pad.position` (`0.000 mm`), matching the human-routed KiCad reference (`209/209` at `0.000 mm`).
   - `GridRouter` ([`crates/pcb-router-grid/src/emit.rs`](../../crates/pcb-router-grid/src/emit.rs)) suppresses the final stub to `pad.copper_center()` whenever a grid segment already makes **Electrical Contact** with the pad rim, terminating `209/209` THT pads at `median = 0.901 mm` from center (`0/209` within `0.1 mm`).
   - Large Eurorack THT pads (pots, jacks, switches, headers) punch `1.0–1.5 mm` radius **Anti-Pads** in the adjacent **Reference Plane**. Both `analyze_pcb.py` (`GP-001`) and [`crates/pcb-drc/src/zones/reference_planes.rs`](../../crates/pcb-drc/src/zones/reference_planes.rs) exempt **Through-Via** **Anti-Pads** from the `0.5 mm` coverage probe, **but neither exempts Through-Hole Pad (THT) Anti-Pads**.
   - As a result, `ShapeRouter`'s `t = 0`/`t = 1` endpoint samples at `0.000 mm` inside THT **Anti-Pads** always fail coverage (even over a 92%-filled `In1.Cu` `GND` **Copper Plane**), whereas `GridRouter`'s `0.901 mm` rim endpoints sit within `0.5 mm` of the surrounding pour.
   - **Once own-THT **Anti-Pads** are credited symmetrically with via **Anti-Pads**, `ShapeRouter` actually triggers ~2× *fewer* `GP-001` findings than `GridRouter` across all four boards (`49` vs. `96` flagged nets; `6` vs. `17` `< 80%` errors; `146` vs. `371` gap samples).**
2. **Secondary causes — Real routing differences (driving the remaining `49` genuine `GP-001` nets):**
   - Base [ADR-0011](../adr/0011-pour-aware-signal-routing-penalties.md) weights are **mathematically identical** in mm-equivalent units (`+0.40×` pour crossing, `2.25 mm` via, `0.375 mm` antipad web, `0.05 mm` bend, `+0.15×` layer bias), but `ShapeRouter` differs in `heuristic_weight = 1.15`, softer per-mm PathFinder present congestion, `routable_layers`-rank `layer_bias` parity on 4-layer boards, and Stage 2 via-pair promotion.
   - All three stages of [`crates/pcb-router-shape/src/post_opt.rs`](../../crates/pcb-router-shape/src/post_opt.rs) **do** evaluate same-layer `pour_cross_penalty_nm_with_scratch`, **but** Stage 2 ([`via_min.rs`](../../crates/pcb-router-shape/src/post_opt/via_min.rs)) willingly promotes via-pair bridges up to `2 × 2.25 / 0.40 = 11.25 mm` from the unpenalized layer (`B.Cu`) onto the penalized reference layer (`F.Cu`), increasing `F.Cu` wirelength by `+36%–53%` on 2-layer boards.
   - Neither router models **opposite-layer Reference Plane voids** (dense `B.Cu` **Surface-Mount Pad (SMD)** + track clusters beneath `F.Cu` traces), which account for the majority of genuine 2-layer gaps.

---

## 1. Cost-Model Comparison: `ShapeRouter` vs. `GridRouter`

In `GridRouter` ([`crates/pcb-router-grid/src/lib.rs`](../../crates/pcb-router-grid/src/lib.rs)), default `pitch = 0.25 mm` and `ortho_cost = 100`, giving an exact conversion of **`400` cost units per `1.0 mm`** (`1` unit = `2.5 µm`). Comparing both engines in mm-equivalent units:

| Cost Term | `GridRouter` (`GridConfig`, `pitch = 0.25 mm`) | `GridRouter` (mm-equiv) | `ShapeRouter` (`ShapeConfig`) | Ratio (`Shape / Grid`) | Source |
|---|---:|---:|---:|---:|---|
| Wirelength (ortho) | `100` / `0.25 mm` | `1.00× L` | `1.00× L` | `1.00×` | [`grid/lib.rs`](../../crates/pcb-router-grid/src/lib.rs), [`shape/astar/search.rs`](../../crates/pcb-router-shape/src/astar/search.rs) |
| Wirelength (45° diag) | `141` / `0.3536 mm` | `0.997× L` | `1.00× L` | `1.00×` | [`grid/lib.rs`](../../crates/pcb-router-grid/src/lib.rs), [`shape/astar/search.rs`](../../crates/pcb-router-shape/src/astar/search.rs) |
| Pour-crossing surcharge | `40` ortho (`56` diag) | **`+0.40× L`** | **`+0.40× L`** (`pour_cross_cost_factor`) | **`1.00×`** | [`grid/pour_penalties.rs`](../../crates/pcb-router-grid/src/pour_penalties.rs), [`shape/pour_penalties.rs`](../../crates/pcb-router-shape/src/pour_penalties.rs) |
| **Through-Via** cost | `900` | **`2.25 mm`** | **`2.25 mm`** (`via_cost`) | **`1.00×`** | [`grid/lib.rs`](../../crates/pcb-router-grid/src/lib.rs), [`shape/engine.rs`](../../crates/pcb-router-shape/src/engine.rs) |
| **Anti-Pad** web penalty | `150` / neighbor (cap `2×`) | **`0.375 mm`** (cap `0.75 mm`) | **`0.375 mm`** (cap `0.75 mm`) | **`1.00×`** | [`grid/pour_penalties.rs`](../../crates/pcb-router-grid/src/pour_penalties.rs), [`shape/pour_penalties.rs`](../../crates/pcb-router-shape/src/pour_penalties.rs) |
| Direction bend cost | `20` | `0.05 mm` | `0.05 mm` (`bend_cost`) | `1.00×` | [`grid/lib.rs`](../../crates/pcb-router-grid/src/lib.rs), [`shape/engine.rs`](../../crates/pcb-router-shape/src/engine.rs) |
| Layer-direction bias | `15` / wrong-dir step | `+0.15× L` | `+0.15× L` (`layer_bias_factor`) | `1.00×` | [`grid/astar/search.rs`](../../crates/pcb-router-grid/src/astar/search.rs), [`shape/astar/search.rs`](../../crates/pcb-router-shape/src/astar/search.rs) |
| `Power`-layer track surcharge | `250` / ortho step | `+2.50× L` | `+2.00× L` (`power_layer_track_surcharge`) | `0.80×` | [`grid/lib.rs`](../../crates/pcb-router-grid/src/lib.rs), [`shape/engine.rs`](../../crates/pcb-router-shape/src/engine.rs) |
| A\* heuristic weight `w` | `1.00` (exact) | `1.00` | **`1.15`** (`heuristic_weight`) | `1.15×` | [`grid/astar/search.rs`](../../crates/pcb-router-grid/src/astar/search.rs), [`shape/astar/search.rs`](../../crates/pcb-router-shape/src/astar/search.rs) |
| PathFinder present (iter `i`) | `(400 + 350(i-1))` / cell | `4.0 mm` / mm overlap (iter 1) | `(1 + 0.75(i-1)) × (1.0 mm + overlap)` (`2.0 mm` for `1 mm` overlap) | `~0.50×` | [`grid/astar.rs`](../../crates/pcb-router-grid/src/astar.rs), [`shape/congestion.rs`](../../crates/pcb-router-shape/src/congestion.rs) |
| PathFinder history inc (iter `i`) | `250 + 100i` / `0.25 mm` cell | `0.875 mm` / `0.25 mm` cell (iter 1) | `0.50 + 0.25i mm` / `0.50 mm` cell (`0.75 mm` iter 1) | `~0.43×` / mm | [`grid/astar.rs`](../../crates/pcb-router-grid/src/astar.rs), [`shape/congestion.rs`](../../crates/pcb-router-shape/src/congestion.rs) |

### Key behavioral divergences despite identical base ADR-0011 weights

1. **Break-even jumper length (`11.25 mm`) + Stage 2 via-pair promotion:** Both routers price a 2-via round-trip layer drop at `2 × 2.25 mm = 4.50 mm`, so a track must run `> 4.50 / 0.40 = 11.25 mm` before switching off a penalized layer pays for two vias. Because `ShapeRouter` runs post-route via-pair promotion ([`via_min.rs`](../../crates/pcb-router-shape/src/post_opt/via_min.rs)) and `GridRouter` does not, `ShapeRouter` actively collapses `< 11.25 mm` detours back onto the penalized layer (`F.Cu`) after PathFinder finishes.
2. **Weighted A\* (`w = 1.15`) without pour-aware heuristic:** In [`crates/pcb-router-shape/src/astar/search.rs`](../../crates/pcb-router-shape/src/astar/search.rs), `heuristic()` inflates Euclidean octilinear distance by `1.15×` while leaving `via_cost_nm` uninflated and ignoring `pour_cross_cost_factor`. This slightly favors staying on the current layer via direct 1-/2-segment doglegs on early expansions.
3. **`layer_bias` parity indexing on 4-layer boards (`combined_unit`):**
   - `GridRouter` ([`crates/pcb-router-grid/src/astar/search.rs`](../../crates/pcb-router-grid/src/astar/search.rs)) keys preferred direction on **stackup index `c.l % 2`**: on `combined_unit` (`F.Cu=0`, `In1.Cu=1 [Power]`, `In2.Cu=2`, `B.Cu=3`), `F.Cu` and `In2.Cu` prefer Horizontal while `B.Cu` prefers Vertical.
   - `ShapeRouter` ([`crates/pcb-router-shape/src/astar/search.rs`](../../crates/pcb-router-shape/src/astar/search.rs)) keys preferred direction on **routable-layer rank `rank % 2`**: `F.Cu (rank 0)` = Horizontal, `In2.Cu (rank 1)` = Vertical, `B.Cu (rank 2)` = Horizontal. Because all `1,029` **Surface-Mount Pads (SMD)** on `combined_unit` sit on `B.Cu`, this shifts `+2,136 mm` (`+41%`) of signal routing onto `B.Cu` (`7,341.77 mm` vs. `5,205.90 mm` in `GridRouter`).

---

## 2. Audit of `ShapeRouter` Post-Optimization (`post_opt.rs`)

[`crates/pcb-router-shape/src/post_opt.rs`](../../crates/pcb-router-shape/src/post_opt.rs) **does not ignore** [ADR-0011](../adr/0011-pour-aware-signal-routing-penalties.md) same-layer pour penalties, **but** it has two concrete gaps with respect to **Reference Plane** preservation:

| Stage | File | Evaluates same-layer `pour_cross`? | Evaluates `Power` `antipad_web`? | Evaluates opposite-layer **Reference Plane** voids? | Behavioral effect on `GP-001` |
|---|---|---|---|---|---|
| 1. Local Cleanup (shortcutting) | [`post_opt/cleanup.rs`](../../crates/pcb-router-shape/src/post_opt/cleanup.rs) | **Yes** (`new_pour_pen > old_pour_pen` rejected) | N/A (planar) | **No** | Cannot increase same-layer pour crossing, but can shortcut a trace over an opposite-layer SMD/track void. |
| 2. Via Minimization (pair promotion) | [`post_opt/via_min.rs`](../../crates/pcb-router-shape/src/post_opt/via_min.rs) + [`post_opt.rs`](../../crates/pcb-router-shape/src/post_opt.rs) (`StrictPourDynamicEvaluator`) | **Yes** (`evaluate_chain_cost_nm`) | **Yes** (with live-via self-exclusion) | **No** | **Actively promotes `< 11.25 mm` bridges from unpenalized `B.Cu` onto penalized `F.Cu`** because saving `2 × via_cost = 4.50 mm` outweighs `+0.40 × L` pour penalty. Cuts vias by `20–41%` on 2-layer boards while adding `+36%–53%` wirelength on `F.Cu`. |
| 3. Trace Spreading | [`post_opt/spread.rs`](../../crates/pcb-router-shape/src/post_opt/spread.rs) | **Yes** (`new_pour > old_pour` rejected) | N/A (planar) | **No** | Preserves same-layer pour penalty; neutral on opposite-layer voids (bounded to `<= min(2 * clearance, 1.0 mm)`). |

---

## 3. Empirical `GP-001` Failure Modes & `penalized_pour_zone_flags` Interaction

### How `penalized_pour_zone_flags` behaves on the four fixtures

All four Eurorack boards place **100% of SMD pads on `B.Cu`** (`0` SMD pads on `F.Cu`) and THT pots/jacks/switches on `F.Cu`:

| Board | Stackup | SMD Pads (`F.Cu` / `B.Cu`) | THT Pads | `GND` **Zone Outlines** | [`penalized_pour_zone_flags`](../../crates/pcb-core/src/seed.rs) Case | Penalized Layer(s) |
|---|---|---:|---:|---|---|---|
| `combined_unit` | 4L (`F.Cu`, `In1.Cu [Power]`, `In2.Cu`, `B.Cu`) | `0` / `1,029` | `370` | `F.Cu`, `In1.Cu`, `In2.Cu`, `B.Cu` | **Case 1** (`GND` has `Power` zone) | **None** (`[false, false, false, false]`) |
| `drum_sequencer` | 2L (`F.Cu`, `B.Cu`) | `0` / `620` | `170` | `F.Cu`, `B.Cu` | **Case 3** (fewest SMDs = `F.Cu`) | **`F.Cu` only** |
| `hi_hat` | 2L (`F.Cu`, `B.Cu`) | `0` / `234` | `67` | `F.Cu`, `B.Cu` | **Case 3** (fewest SMDs = `F.Cu`) | **`F.Cu` only** |
| `kick_drum` | 2L (`F.Cu`, `B.Cu`) | `0` / `160` | `83` | `F.Cu`, `B.Cu` | **Case 3** (fewest SMDs = `F.Cu`) | **`F.Cu` only** |

### Separating the THT **Anti-Pad** artifact from genuine routing-induced `GP-001` gaps

Running `analyze_pcb.py --full`'s exact `return_path_continuity` algorithm on all eight exported boards (`4` fixtures × `2` routers) with and without own-THT **Anti-Pad** credit (symmetric with `analyze_pcb.py`'s existing `_in_via_antipad` credit):

| Board | Engine | Track Length (`F.Cu` / `In2.Cu` / `B.Cu` mm) | Vias (sig / stitch) | Baseline `GP-001` Nets (`<80%` / `80–95%`, gaps) | **+Own-THT Anti-Pad Credit** Nets (`<80%` / `80–95%`, gaps) | Remaining Genuine Gap Pairs |
|---|---|---|---:|---:|---:|---|
| `combined_unit` | `grid-pathfinder` | `5,390` / `3,543` / `5,206` | `704` / `98` | `21` (`4` / `17`, `85` gaps) | `21` (`4` / `17`, `85` gaps) | `B.Cu→In2.Cu: 85` |
| `combined_unit` | `shape-pathfinder` | `4,795` / `3,350` / `7,342` | `748` / `99` | **`73`** (`13` / `60`, `180` gaps) | **`4`** (`0` / `4`, `10` gaps) | `B.Cu→In2.Cu: 10` (`F.Cu→In1: 0`, `In2→In1: 0`) |
| `drum_sequencer` | `grid-pathfinder` | `1,177` / `—` / `4,504` | `307` / `197` | `44` (`7` / `37`, `176` gaps) | `44` (`7` / `37`, `175` gaps) | `B.Cu→F.Cu: 90`, `F.Cu→B.Cu: 85` |
| `drum_sequencer` | `shape-pathfinder` | `1,656` / `—` / `4,567` | `263` / `71` | **`73`** (`14` / `59`, `180` gaps) | **`20`** (`3` / `17`, `64` gaps) | `B.Cu→F.Cu: 22`, `F.Cu→B.Cu: 42` |
| `hi_hat` | `grid-pathfinder` | `526` / `—` / `1,459` | `210` total | `24` (`6` / `18`, `89` gaps) | `24` (`6` / `18`, `89` gaps) | `B.Cu→F.Cu: 40`, `F.Cu→B.Cu: 49` |
| `hi_hat` | `shape-pathfinder` | `715` / `—` / `1,565` | `122` / `45` | **`26`** (`8` / `18`, `94` gaps) | **`17`** (`3` / `14`, `55` gaps) | `B.Cu→F.Cu: 15`, `F.Cu→B.Cu: 40` |
| `kick_drum` | `grid-pathfinder` | `265` / `—` / `1,240` | `83` / `43` | `8` (`0` / `8`, `24` gaps) | `7` (`0` / `7`, `22` gaps) | `B.Cu→F.Cu: 12`, `F.Cu→B.Cu: 10` |
| `kick_drum` | `shape-pathfinder` | `407` / `—` / `1,260` | `56` / `18` | **`25`** (`4` / `21`, `67` gaps) | **`8`** (`0` / `8`, `17` gaps) | `B.Cu→F.Cu: 4`, `F.Cu→B.Cu: 13` |
| **4-Board Total** | `grid-pathfinder` | — | — | **`97` (`17` / `80`, `374` gaps)** | **`96` (`17` / `79`, `371` gaps)** | — |
| **4-Board Total** | `shape-pathfinder` | — | — | **`197` (`39` / `158`, `521` gaps)** | **`49` (`6` / `43`, `146` gaps)** | — |

### Proof of the THT-endpoint mechanism (`combined_unit`, `209` signal THT pads)

| Variant | Signal THT Pads Ending `< 0.01 mm` from `pad.position` | Ending `>= 0.30 mm` from `pad.position` | Median Distance to `pad.position` | `pcb-drc` `ReferencePlaneVoid` Warnings |
|---|---:|---:|---:|---:|
| KiCad `reference` | `209 / 209` | `0 / 209` | `0.000 mm` | *(ref)* |
| `shape-pathfinder` | `209 / 209` | `0 / 209` | `0.000 mm` | `326` |
| `grid-pathfinder` | `0 / 209` | `209 / 209` | `0.901 mm` | `88` |

The exact same gap exists in [`crates/pcb-drc/src/zones/reference_planes.rs`](../../crates/pcb-drc/src/zones/reference_planes.rs): `check_reference_planes` queries `feature_trees.via_trees[ref_slot]` for via **Anti-Pad** exemptions, but does **not** exempt same-net **Through-Hole Pad (THT)** **Anti-Pads** at track endpoints.

### Breakdown of the four distinct `GP-001` failure modes

1. **Mode 1 — Own-THT **Anti-Pad** endpoint sampling artifact (`148` of `197` flagged nets in `shape-pathfinder`, `0–1` in `grid-pathfinder`):**
   - Accounts for `69/73` flagged nets on `combined_unit` (including `100%` of `F.Cu→In1.Cu` and `In2.Cu→In1.Cu` gaps), `53/73` on `drum_sequencer`, `9/26` on `hi_hat`, and `17/25` on `kick_drum`.
   - Short 2-pin THT-to-THT or THT-to-SMD nets (`3–10 mm`, `4–7` sample points) drop to `25%–75%` reported coverage purely from their endpoint samples, triggering `GP-001` `CRITICAL`/`HIGH` errors.
2. **Mode 2 — Genuine 2-layer `F.Cu → B.Cu` opposite-layer void crossings (`95` of `136` remaining 2-layer gap samples in `shape-pathfinder`):**
   - `F.Cu` traces routed over dense `B.Cu` SMD footprints + `B.Cu` tracks where `B.Cu`'s **Filled Copper Zone** cannot pour (`52–74%` `B.Cu` fill).
   - Amplified by `via_min.rs` promoting `< 11.25 mm` bridges onto `F.Cu` (`+36%–53%` more `F.Cu` wirelength than `GridRouter`).
3. **Mode 3 — Genuine 2-layer `B.Cu → F.Cu` opposite-layer void crossings (`41` of `136` remaining 2-layer gap samples in `shape-pathfinder`):**
   - `B.Cu` traces crossing beneath `F.Cu` tracks or unstitchable **Dead Copper**-removed pockets in `F.Cu`'s pour (`77–88%` `F.Cu` fill).
   - Notably, `ShapeRouter` actually has **3.5× fewer** genuine `B.Cu → F.Cu` gaps than `GridRouter` (`41` vs. `142` across the three 2-layer boards).
4. **Mode 4 — Genuine 4-layer `B.Cu → In2.Cu` opposite-layer void crossings on `combined_unit` (`10` remaining gap samples in `shape-pathfinder` vs. `85` in `grid-pathfinder`):**
   - Because `penalized_pour_zone_flags` Case 1 disables pour-crossing penalties on `In2.Cu` when `In1.Cu` is a `GND` **Power Layer**, `In2.Cu` carries `3,350–3,543 mm` of signal tracks that carve local voids in `In2.Cu`'s `86–87%` `GND` pour directly above `B.Cu` traces.

---

## 4. Concrete Design Options & Trade-Offs for Decision Ticket #405

| Option | Target | Mechanism | Expected Impact | Trade-Offs / Risks |
|---|---|---|---|---|
| **Option 1: Fix THT **Anti-Pad** exemption in `pcb-drc` (and note upstream `analyze_pcb.py`)** | [`crates/pcb-drc/src/zones/reference_planes.rs`](../../crates/pcb-drc/src/zones/reference_planes.rs) | Exempt track samples inside a **Through-Hole Pad (THT)** **Anti-Pad** on `ref_slot` (matching the existing `via_trees[ref_slot]` exemption). Do **not** change `ShapeRouter` to stop at THT rims. | Eliminates ~75% of false `ReferencePlaneVoid` warnings in `pcb-drc` (`combined_unit`: `326 → ~10–30`), aligns internal DRC with physical reality, and prevents optimizing `ShapeRouter` against a phantom metric. | Does not change external `kicad-happy` `analyze_pcb.py` output until `kicad-happy` also adds THT **Anti-Pad** credit (should be documented as a known external-tool caveat or reported upstream). |
| **Option 2: Guard `via_min.rs` against promoting onto penalized pour layers** | [`crates/pcb-router-shape/src/post_opt/via_min.rs`](../../crates/pcb-router-shape/src/post_opt/via_min.rs) | Reject via-pair promotions where `layer_a` incurs strictly higher `pour_cross_penalty` than `layer_b` (or apply a higher pour-protection multiplier during via-pair promotion). | Prevents `post_opt` from moving `< 11.25 mm` bridges from `B.Cu` onto `F.Cu` on 2-layer boards; directly reduces Mode 2 (`F.Cu → B.Cu`) and Mode 3 (`B.Cu → F.Cu`) genuine gaps. | Slightly increases via count on 2-layer boards (trading back part of `ShapeRouter`'s via advantage over `GridRouter`). |
| **Option 3: Raise `pour_cross_cost_factor` (e.g. `0.40 → 0.60–0.80`)** | [`crates/pcb-router-shape/src/pour_penalties.rs`](../../crates/pcb-router-shape/src/pour_penalties.rs) | Shortens the 2-via break-even length from `11.25 mm` to `5.6–7.5 mm` in both A\* and `post_opt`. | Keeps more 2-layer routing off `F.Cu`, preserving `F.Cu` pour continuity and reducing `F.Cu` exposure to `B.Cu` SMD voids. | Increases via count and may worsen `B.Cu` congestion / `GP-004` fill ratio on dense 2-layer boards (needs coordination with the 2-layer `B.Cu` bias work under [#403](https://github.com/domesticmouse/pcb-router-rs/issues/403)). |
| **Option 4: Opposite-layer static SMD-pad void penalty** | [`crates/pcb-router-shape/src/pour_penalties.rs`](../../crates/pcb-router-shape/src/pour_penalties.rs) | Precompute static high-density SMD pad clusters on the opposite **Reference Plane** layer and apply a small O(1) soft surcharge to traces crossing over them. | Directly targets Mode 2 (`F.Cu → B.Cu`, `95` of `136` genuine 2-layer gaps in `ShapeRouter`) without invoking `pcb-pour` inside PathFinder. | Adds new precomputation and tuning surface; only needed if Options 1 + 2 leave unacceptable Mode 2 gaps. |
| **Option 5: 4-layer `In2.Cu` mixed-plane protection / `layer_bias` alignment** | [`crates/pcb-core/src/seed.rs`](../../crates/pcb-core/src/seed.rs), [`crates/pcb-router-shape/src/astar/search.rs`](../../crates/pcb-router-shape/src/astar/search.rs) | Penalize `In2.Cu` pour crossings when `In2.Cu` is the **Reference Plane** for `B.Cu`, or align `layer_bias` parity with `GridRouter`. | Reduces `B.Cu → In2.Cu` crossings on 4-layer boards with inner `Signal` pours. | **Low priority for `ShapeRouter`:** after Option 1, `ShapeRouter` already has only `4` flagged nets (`0` errors, `10` gaps) on `combined_unit`. |

### Recommended Sequencing for #405

1. **Adopt Option 1 unconditionally** so `pcb-drc` and `pcb-bench` stop penalizing standard center-terminated **Through-Hole Pads (THT)** (and note the identical `analyze_pcb.py` THT **Anti-Pad** omission in review baselines).
2. **Evaluate Option 2** (`via_min.rs` pour-layer promotion guard) with a quick A/B `pcb-bench` run on the 10 KiCad fixtures to measure genuine Mode 2/3 gap reduction vs. via count.
3. **Defer Options 3–5** unless the post-(Option 1 + Option 2) benchmark still shows meaningful genuine `GP-001` regressions, and coordinate any 2-layer `F.Cu`/`B.Cu` weight tuning with the `GP-004` 2-layer balance work under [#403](https://github.com/domesticmouse/pcb-router-rs/issues/403).
