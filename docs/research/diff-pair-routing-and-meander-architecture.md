# Research: Coupled Differential-Pair Routing and Meander Tuning Architecture in `grid-pathfinder` and `shape-pathfinder`

**Date:** 2027-01-02
**Ticket:** [#432](https://github.com/domesticmouse/pcb-router-rs/issues/432) (`wayfinder:research`)
**Map:** [#429](https://github.com/domesticmouse/pcb-router-rs/issues/429) (Differential Pairs and Length/Skew Matching, [#325](https://github.com/domesticmouse/pcb-router-rs/issues/325))
**Feeds Decisions:** [#436](https://github.com/domesticmouse/pcb-router-rs/issues/436) (Coupled diff-pair routing architecture), [#437](https://github.com/domesticmouse/pcb-router-rs/issues/437) (Shared meander tuning architecture & `PourPipeline` integration)

**Primary sources audited:**
- Workspace configuration, domain language, and core types: [`Cargo.toml`](../../Cargo.toml), [`GLOSSARY.md`](../../GLOSSARY.md), [`crates/pcb-core/src/board.rs`](../../crates/pcb-core/src/board.rs), [`crates/pcb-core/src/board/types.rs`](../../crates/pcb-core/src/board/types.rs), [`crates/pcb-core/src/geom.rs`](../../crates/pcb-core/src/geom.rs), [`crates/pcb-core/src/solution.rs`](../../crates/pcb-core/src/solution.rs), [`crates/pcb-core/src/router.rs`](../../crates/pcb-core/src/router.rs), [`crates/pcb-core/src/legality.rs`](../../crates/pcb-core/src/legality.rs)
- Grid routing engine (`pcb-router-grid`): [`crates/pcb-router-grid/src/lib.rs`](../../crates/pcb-router-grid/src/lib.rs), [`crates/pcb-router-grid/src/grid.rs`](../../crates/pcb-router-grid/src/grid.rs), [`crates/pcb-router-grid/src/obstacles.rs`](../../crates/pcb-router-grid/src/obstacles.rs), [`crates/pcb-router-grid/src/astar.rs`](../../crates/pcb-router-grid/src/astar.rs), [`crates/pcb-router-grid/src/astar/net_route.rs`](../../crates/pcb-router-grid/src/astar/net_route.rs), [`crates/pcb-router-grid/src/astar/search.rs`](../../crates/pcb-router-grid/src/astar/search.rs), [`crates/pcb-router-grid/src/astar/entries.rs`](../../crates/pcb-router-grid/src/astar/entries.rs), [`crates/pcb-router-grid/src/emit.rs`](../../crates/pcb-router-grid/src/emit.rs)
- Shape routing engine (`pcb-router-shape`): [`crates/pcb-router-shape/src/lib.rs`](../../crates/pcb-router-shape/src/lib.rs), [`crates/pcb-router-shape/src/engine.rs`](../../crates/pcb-router-shape/src/engine.rs), [`crates/pcb-router-shape/src/engine/pathfinder.rs`](../../crates/pcb-router-shape/src/engine/pathfinder.rs), [`crates/pcb-router-shape/src/engine/net_route.rs`](../../crates/pcb-router-shape/src/engine/net_route.rs), [`crates/pcb-router-shape/src/astar.rs`](../../crates/pcb-router-shape/src/astar.rs), [`crates/pcb-router-shape/src/astar/expand.rs`](../../crates/pcb-router-shape/src/astar/expand.rs), [`crates/pcb-router-shape/src/escape.rs`](../../crates/pcb-router-shape/src/escape.rs), [`crates/pcb-router-shape/src/congestion.rs`](../../crates/pcb-router-shape/src/congestion.rs), [`crates/pcb-router-shape/src/spatial.rs`](../../crates/pcb-router-shape/src/spatial.rs), [`crates/pcb-router-shape/src/post_opt.rs`](../../crates/pcb-router-shape/src/post_opt.rs)
- Pour & EMI pipeline (`pcb-pour`) and DRC (`pcb-drc`): [`crates/pcb-pour/src/pipeline.rs`](../../crates/pcb-pour/src/pipeline.rs), [`crates/pcb-pour/src/emi/return_path.rs`](../../crates/pcb-pour/src/emi/return_path.rs), [`crates/pcb-pour/src/legality.rs`](../../crates/pcb-pour/src/legality.rs), [`crates/pcb-drc/src/checks.rs`](../../crates/pcb-drc/src/checks.rs), [`crates/pcb-drc/src/zones/slivers.rs`](../../crates/pcb-drc/src/zones/slivers.rs), [`crates/pcb-drc/src/zones/reference_planes.rs`](../../crates/pcb-drc/src/zones/reference_planes.rs)
- Upstream EDA & algorithm literature:
  - KiCad PNS router (`KiCad/kicad-source-mirror`, `pcbnew/router/`): `PNS::DIFF_PAIR_PLACER` (`pns_diff_pair_placer.*`), `PNS::DP_MEANDER_PLACER` (`pns_dp_meander_placer.*`), `PNS::MEANDER_PLACER` (`pns_meander.*`, `pns_meander_placer_base.*`)
  - Academic PCB routing & length-matching literature: McMurchie & Ebeling (1995) *PathFinder*; Ozdal & Wong (2004–2007) *Length-Matching Routing for High-Speed Printed Circuit Boards* (IEEE TCAD, Lagrangian relaxation & trombone/meander allocation); Yan & Wong (2008–2009) *BSG-Route* / topology-aware length-constrained PCB routing (IEEE TCAD)

---

## Executive Summary

1. **Coupled Differential-Pair Routing (Q1 → feeds [#436](https://github.com/domesticmouse/pcb-router-rs/issues/436)):**
   - **Recommended architecture for BOTH `GridRouter` and `ShapeRouter`: Centerline / Virtual-Supertrace Corridor Search + Exact Octilinear Dual-Track Expansion**, paired with an **uncoupled pad breakout/gather phase** and **coupled PathFinder `RouteUnit` scheduling** (routing differential pairs *before* single-ended nets, and ripping up/rerouting `(net_p, net_n)` atomically).
   - **Why it wins over Coupled Dual-Wavefront A\* and Sequential Push/Pull:**
     - In `GridEngine` ([`grid.rs`](../../crates/pcb-router-grid/src/grid.rs)), a virtual supertrace of width $W_{\text{eff}} = 2w + g$ reuses the existing `NetRuleHalos`, `PairwiseAnnulusHalos`, and `apply_annular_net_deltas` machinery with **zero extra per-cell array memory** (whereas an 8-orientation dual-wavefront A\* would inflate `g_score`/`parent`/`seen_gen` by $8\times$, adding ~180 MB on `combined_unit`'s 1.87M cells). Expanded P/N tracks use continuous `Nm(i64)` coordinates (just like existing `StubSegment`s) so sub-pitch intra-pair gaps (e.g., $w = 0.20\text{ mm}, g = 0.15\text{ mm} \Rightarrow \pm 0.175\text{ mm}$ offset on a $0.25\text{ mm}$ grid) are represented with **zero quantization error**.
     - In `ShapeEngine` ([`engine.rs`](../../crates/pcb-router-shape/src/engine.rs)), `AstarQuery::active_w` and uninflated raw-AABB indices (`StaticIndex`, `CoarseBinGrid`) already evaluate arbitrary continuous widths via `pcb_core::distance`, making virtual-supertrace search native to `run_hybrid_c2_astar_with_trunks_observed` ([`astar.rs`](../../crates/pcb-router-shape/src/astar.rs)) without blowing `ASTAR_SCRATCH_SOFT_SHRINK_CAP` (`64_000`) or `max_pops_per_connection` (`200_000`). `ShapeEngine::run_post_optimization` ([`post_opt.rs`](../../crates/pcb-router-shape/src/post_opt.rs)) must guard coupled diff-pair segments so single-net cleanup or trace spreading never decouples P from N.
2. **Asymmetric Pad Entry/Exit & Matched-Pair Via Transitions (Q2 → feeds [#436](https://github.com/domesticmouse/pcb-router-rs/issues/436)):**
   - Synthesize **Coupled Handoff Portals** `(center_pos, layer_idx, heading_dir, polarity, stub_p, stub_n)` from each terminal pad pair using the existing ADR-0014 **Neckdown** escape solvers (`resolve_pad_entries_for_pad` in `pcb-router-grid`, `compute_pad_escapes` in `pcb-router-shape`) plus short 1–2 segment octilinear gather stubs bounded by `max_uncoupled_length`. Track 1-bit pair polarity so opposite-polarity terminals naturally select a complementary approach heading or legal gather swap.
   - Emit **symmetric matched-pair via transitions** perpendicular to the centerline travel direction at separation $\text{via\_pitch} = \max(d_{\text{via}} + \text{diff\_pair\_via\_gap},\; d_{\text{drill}} + c_{\text{h2h}},\; d_{\text{via}} + c_{\text{eff}})$ with symmetric $\pm 45^\circ$ flare/taper stubs (zero added skew).
   - **Critical `PourPipeline` Return-Path Via finding:** `run_return_path_pass` ([`return_path.rs:85`](../../crates/pcb-pour/src/emi/return_path.rs#L85)) currently processes each signal **Through-Via** independently and applies greedy cluster deduplication within `max_distance` (`2–3 mm`), which places a single *asymmetric* **Return-Path Via** next to whichever of $(V_P, V_N)$ sorts first by `(x, y)` and skips its mate. Furthermore, `antipad_grid` (`antipad_web_cost`) should exempt a diff-pair via from penalizing its own mate's **Anti-Pad** (merged anti-pads around a diff-pair via pair are electrically desirable).
3. **Length & Intra-Pair Skew Meander/Trombone Tuning (Q3 → feeds [#437](https://github.com/domesticmouse/pcb-router-rs/issues/437)):**
   - **Recommended architecture: A shared post-route pass in a dedicated `crates/pcb-tune` crate** (depending only on `pcb-core`) operating on `RoutingSolution` **immediately after Stage 1 signal routing and before `PourPipeline` Stage 2 initial copper fills** (and composable via a `TuningRouter<R>` wrapper when `board.zones.is_empty()`).
   - **Why shared & pre-pour:** Avoids duplicating ~1,500 LOC of geometric trombone synthesis across `GridRouter` and `ShapeRouter`, gives `GridRouter` continuous nanometer-accurate meander amplitudes (essential for $\le 0.1\text{ mm}$ skew tolerances), and allows `pcb-pour` Stage 2 to pour around tuned meanders cleanly with zero extra refill passes. Tuned tracks should be marked immutable during Stage 3 Tier-3 recovery (`recover_tier3_bounded_ripup`).
   - **Primitives & DRC safety:** Use **exact integer `Nm(i64)` $45^\circ$-chamfered octilinear meanders** (`Track` round-capped capsules — no new `ArcTrack` schema needed across `pcb-core`/`pcb-drc`/`pcb-pour`/`pcb-io`). Validate every candidate bump using `pcb_core::legality` (`LegalityMargin::pour(0)` with `+16 nm` margin) over an ephemeral per-layer `AabbTree` + append tail (mirroring `DynamicCopperIndex` in [`crates/pcb-pour/src/legality.rs:92`](../../crates/pcb-pour/src/legality.rs#L92)). Enforce $135^\circ$ interior bend angles and minimum leg spacing $s \ge \max(c_{\text{eff}}, 2w)$ (preferring $3w$) to guarantee zero **Copper Sliver** warnings ([`slivers.rs`](../../crates/pcb-drc/src/zones/slivers.rs)), and constrain meander excursions to remain inside the host segment's adjacent **Zone Outline** to avoid **Reference Plane** void or **Split Plane** crossing warnings ([`reference_planes.rs`](../../crates/pcb-drc/src/zones/reference_planes.rs)).

---

## 1. Codebase Audit: Existing Engine & Pipeline Baseline

### 1.1 `pcb-core` Geometry, Solution, and Legality Primitives

- **Track & Via primitives ([`crates/pcb-core/src/solution.rs`](../../crates/pcb-core/src/solution.rs)):**
  - `Track { net: NetId, layer: LayerId, start: Point, end: Point, width: Nm }` is strictly a straight round-capped capsule (`Segment`). There is no `ArcTrack` primitive in `RoutingSolution`, `pcb-drc`, `pcb-pour`, or `pcb-io`.
  - `Via` supports `start_layer..=end_layer` (**Via Span**), `ViaKind::Standard | Micro`, `ViaProtection`, and optional `flashed_layers`.
  - `Point` and `Nm` are exact `i64` nanometers; `is_octilinear(a, b)` ([`crates/pcb-core/src/geom.rs:84`](../../crates/pcb-core/src/geom.rs#L84)) enforces `dx == 0 || dy == 0 || dx == dy` in overflow-free `u64`.
- **Single-source-of-truth legality ([`crates/pcb-core/src/legality.rs`](../../crates/pcb-core/src/legality.rs)):**
  - `NetClearanceIndex` provides $O(1)$ per-net `trace_width`, `target_trace_width`, `clearance`, and `effective_clearance(a, b)`.
  - Zero-dependency predicates (`check_track_track`, `check_track_pad`, `check_track_via`, `check_track_keepout`, `check_track_copper_graphic`, `check_board_edge_margin`, `check_via_*`) are shared between `pcb-drc` (`LegalityMargin::DRC`, `-1.0 nm` tolerance) and `pcb-pour` (`LegalityMargin::pour(0)`, `+16.0 nm` conservative margin).
- **Composable router boundary ([`crates/pcb-core/src/router.rs`](../../crates/pcb-core/src/router.rs)):**
  - `SeededRouter::route_seeded_observed` accepts `RouteSeed` (`locked_tracks`, `locked_vias`, `existing_tracks`, `existing_vias`, `skip_nets`, `plane_trunks`, `allow_power_layer_tracks`, `allow_ripup`).
  - Workspace lint `[workspace.lints.rust] unsafe_code = "forbid"` applies across all crates ([`Cargo.toml:34`](../../Cargo.toml#L34)).

### 1.2 `pcb-router-grid` Architecture & Budgets

- **Dense 3D grid (`GridEngine`, [`crates/pcb-router-grid/src/grid.rs:675`](../../crates/pcb-router-grid/src/grid.rs#L675)):**
  - Default pitch `GridConfig::pitch = 250 µm` ([`crates/pcb-router-grid/src/lib.rs:73`](../../crates/pcb-router-grid/src/lib.rs#L73)), hard cap `MAX_GRID_CELLS = 20_000_000`.
  - Per-cell dense arrays: `static_flags: Vec<u8>` (1 B), `occ_track/occ_via/occ_diag_slash/occ_diag_bslash: Vec<u16>` (8 B), `history/history_diag: Vec<u32>` (8 B), `g_score/parent/seen_gen/tree_gen: Vec<u32>` (16 B) — **33 B/cell** before `PadObstacleGrid`, `PourPenaltyGrid`, and `AntipadWebGrid`. On `combined_unit` (1.87M cells), base arrays already consume ~62 MB.
  - `HeapItem` ([`crates/pcb-router-grid/src/astar.rs:41`](../../crates/pcb-router-grid/src/astar.rs#L41)) is tightly packed to 16 B (`f: u32, g: u32, idx: u32, dir: u8`).
- **Variable-width & off-grid support:**
  - `NetRuleHalos` + `PairwiseAnnulusHalos` ([`grid.rs:283,361`](../../crates/pcb-router-grid/src/grid.rs#L283)) precompute 12-table circular/diagonal halo offsets per distinct `NetRuleKey { trace_width, clearance, via_diameter, via_drill }`, applying exact `+1`/`-1` annular deltas (`apply_annular_net_deltas` / `rollback_annular_net_deltas`) around each net's search.
  - Lazy exact BVH segment verification (`PAD_EDGE_NEARBY`, `FIXED_EDGE_NEARBY`, `is_segment_blocked_by_foreign_pad`, `is_stub_clear`) catches exact continuous pad/keepout/fixed-copper clearances on the fly.
  - `NetRoute` ([`grid.rs:131`](../../crates/pcb-router-grid/src/grid.rs#L131)) already stores continuous off-grid `stub_segments: Vec<StubSegment>` alongside `stub_check_cells` and `necked_stub_checks` for PathFinder conflict detection, and `emit_net_geometry` ([`emit.rs:19`](../../crates/pcb-router-grid/src/emit.rs#L19)) emits both grid-aligned collinearly-merged tracks and continuous off-grid stubs.
- **PathFinder loop ([`crates/pcb-router-grid/src/astar.rs:308`](../../crates/pcb-router-grid/src/astar.rs#L308)):**
  - Routes `ordered_routable_nets` (ascending bbox half-perimeter) for up to `max_iterations = 40`, escalating `present_penalty = 400 + 350*(iter-1)` and `history_increment = 250 + 100*iter`.

### 1.3 `pcb-router-shape` Architecture & Budgets

- **Continuous Hybrid C2 engine (`ShapeEngine`, [`crates/pcb-router-shape/src/engine.rs:320`](../../crates/pcb-router-shape/src/engine.rs#L320)):**
  - `StaticIndex` ([`spatial.rs`](../../crates/pcb-router-shape/src/spatial.rs)) stores **uninflated raw copper AABBs** in `pcb_core::spatial::AabbTree`; `CoarseBinGrid` (`3 mm` bins, `MAX_COARSE_BINS = 4_000_000`) stores dynamic `DynTrack`/`DynVia` with $O(1)$ insert/remove, LIFO slot recycling, and a `has_history` bitset.
  - `AstarScratch` ([`astar.rs:94`](../../crates/pcb-router-shape/src/astar.rs#L94)) keys states by `StateKey = (i64, i64, u8)` with soft shrink cap `ASTAR_SCRATCH_SOFT_SHRINK_CAP = 64_000` and adaptive pop budget up to `max_pops_per_connection = 200_000`.
  - Expansion ([`astar/expand.rs`](../../crates/pcb-router-shape/src/astar/expand.rs)) combines 1-/2-segment direct octilinear doglegs, coarse/local Steiner steps (`2.0 mm` / `0.5 mm`), `EscapeRails`, and `OctEnvelope` / `polygon_walkaround_vertices` clearance-hugging walkarounds.
- **PathFinder & post-opt ([`engine/pathfinder.rs`](../../crates/pcb-router-shape/src/engine/pathfinder.rs), [`post_opt.rs`](../../crates/pcb-router-shape/src/post_opt.rs)):**
  - Decoupled exact geometric conflict detection (`detect_dynamic_conflicts`) + sparse `0.5 mm` `SparseHistoryMap` + 1-hop stagnation neighbor rip-up (`STAGNATION_THRESHOLD = 3`, `STAGNATION_NEIGHBOR_RADIUS_NM = 2.0 mm`).
  - Single-pass `run_post_optimization` runs Phase A (local cleanup + via minimization) and Phase B (`2` global passes of trace spreading) across eligible nets in ascending `NetId` order.

---

## 2. Q1: Coupled Differential-Pair Routing Architectures

### 2.1 Candidate Comparison

| Criterion | Option A: Centerline / Virtual-Supertrace Corridor + Dual-Track Expansion | Option B: Coupled Dual-Wavefront A\* (`(pos_p, pos_n)` Product Space) | Option C: Sequential Route-P then Hug-N (Push/Pull) |
| :--- | :--- | :--- | :--- |
| **Core Mechanism** | Route a single virtual centerline of width $W_{\text{eff}} = 2w + g$ between coupled breakout portals; expand centerline into exact $\pm(w+g)/2$ mitered octilinear P/N tracks. | Search joint state `(cell_p, cell_n, layer)` (or `(center, orientation, polarity)`) maintaining `dist(p, n) ≈ w + g`. | Route `net_p` first (optionally inflated), then route `net_n` with proximity bonus to `net_p`. |
| **`GridRouter` Memory Impact** | **0 B/cell extra.** Reuses `NetRuleHalos` (`W_eff = 2w + g`) and `g_score`/`parent`/`seen_gen` directly. | **~8× search state blowup** (`+96–180 MB` on `combined_unit`) or sparse `FxHashMap` losing dense cache locality. | 0 B/cell extra, but requires extra proximity-field array or per-step distance queries. |
| **`ShapeRouter` Search & Pop Budget** | **Native fit.** `AstarQuery::active_w = 2w + g` works directly on `StaticIndex` + `CoarseBinGrid` + `OctEnvelope` walkarounds within existing `200_000` pop cap. | Multiplies `StateKey`, `expand_direct_doglegs`, and walkaround branching by $8\times$; routinely hits `PopCap` in dense regions. | `net_p` takes 1-track gaps that `net_n` cannot legally follow, causing uncoupled detours or rip-up thrashing. |
| **Sub-Pitch Gap Fidelity** | **Exact `Nm(i64)`.** Centerline expands to continuous $\pm(w+g)/2$ offsets even when $(w+g)/2$ is not a multiple of `0.25 mm` grid pitch. | Quantized to grid pitch in `GridRouter` unless off-grid continuous offsets are layered on top anyway. | Inconsistent gap around obstacles and bends; frequent intra-pair clearance violations. |
| **PathFinder Rip-Up Semantics** | **Clean atomic `RouteUnit`.** `(net_p, net_n)` are stamped, conflict-checked, and ripped up together. | Atomic, but slow per rip-up iteration. | Non-atomic; ripping up N without P leaves P blocking N's corridor. |
| **Asymmetric Breakout & Local Obstacle Split** | Handled cleanly by dedicated pre-search **Coupled Handoff Portal** gather phase (and optional local split fallback if needed). | Can handle local splits natively inside search, at massive state-space cost. | Handles breakout naturally, but fails coupled trunk quality. |
| **Verdict** | **Recommended for both engines** | Rejected (memory & pop-cap blowup) | Rejected (corridor-starvation & thrashing) |

### 2.2 Detailed Architecture for Option A in Both Engines

#### A. Shared Geometric Kernel: Exact Integer Octilinear Centerline Expansion
A centerline polyline $C_0, C_1, \dots, C_k$ on a single layer where every segment $e_i = (C_i, C_{i+1})$ is strictly octilinear (`dx == 0 || dy == 0 || dx == dy`) expands into two parallel polylines $P$ and $N$ at perpendicular half-pitch $h = (w + g) / 2$:
- For an orthogonal segment (unit normal $\hat{n} \in \{(\pm 1, 0), (0, \pm 1)\}$), the offset line is shifted by exact integer $h_{\text{ortho}} = h$.
- For a $45^\circ$ diagonal segment (unit normal $\hat{n} = (\pm 1/\sqrt{2}, \pm 1/\sqrt{2})$), the perpendicular shift along $x \pm y = \text{const}$ is $h_{\text{diag}} = \text{round}(h \cdot \sqrt{2})$ in Manhattan intercept units (so each coordinate shifts by $\pm h / \sqrt{2}$, preserving exact $45^\circ$ slope `|dx| == |dy|`!).
- **Mitered $45^\circ$ corner vertices:** Where an orthogonal segment meets a $45^\circ$ segment, the intersection of the two exact offset lines $x = x_0 \pm h$ and $x \pm y = c_0 \pm h_{\text{diag}}$ has **exact integer `Nm(i64)` coordinates**! Consequently:
  1. Every expanded segment satisfies `pcb_core::is_octilinear` identically (zero floating-point slope drift).
  2. The outer track is longer by $2 h \tan(22.5^\circ) \approx 0.8284\,h$ per $45^\circ$ bend while the inner track is shorter by the same amount, yielding exact deterministic per-bend skew $\Delta L_{45^\circ} = 2(w+g)\tan(22.5^\circ)$ (and $2(w+g)$ per $90^\circ$ bend) that the meander tuner compensates cleanly.
- **Self-intersection guard:** On short jogs where a centerline segment is shorter than $2 h \tan(22.5^\circ)$, the inner offset collapses; centerline A\* must either enforce a minimum segment length between consecutive same-side bends or the expander trims collapsed inner corners cleanly.

#### B. Integration into `GridRouter` (`crates/pcb-router-grid`)
1. **Net ordering & `RouteUnit` abstraction:** Group differential pairs `(net_p, net_n)` into coupled `RouteUnit::DiffPair` entries scheduled **ahead of single-ended nets** in `GridEngine::run` ([`astar.rs:325`](../../crates/pcb-router-grid/src/astar.rs#L325)) so pairs claim straight, low-via corridors before single-ended clutter fills the board.
2. **Supertrace rule class:** Register a synthetic `NetRuleKey` with `trace_width = 2*w + g`, `clearance = c_ext`, `via_diameter = via_pitch + via_d`, `via_drill = via_pitch + via_drill` in `GridEngine::rule_halos` ([`grid.rs:706`](../../crates/pcb-router-grid/src/grid.rs#L706)). Existing `apply_annular_net_deltas` / `rollback_annular_net_deltas` automatically enforce the wider corridor clearance against all already-routed single-ended nets in $O(1)$ per cell during A\*!
3. **Dual-net pad/fixed-copper exemption:** During supertrace A\* between coupled breakout portals, `pad_obstacles.begin_net` and `fixed_copper.begin_net` ([`astar/net_route.rs:88-90`](../../crates/pcb-router-grid/src/astar/net_route.rs#L88-L90)) unmark **both** `net_p` and `net_n` (paired with `end_net` rollback for both).
4. **Continuous expansion & PathFinder stamping:** Once centerline A\* returns `Vec<Cell>`, expand it into continuous `net_p` and `net_n` tracks + matched vias, storing them in `NetRoute::stub_segments` / `seeded_vias` (or dedicated `DiffPairRoute` fields) and stamping their `occ_track`/`occ_via`/`occ_diag_*` halos into the grid so subsequent nets negotiate around the exact expanded P/N footprint rather than an over-conservative rectangular box.
5. **Emit:** `emit_net_geometry` emits the continuous expanded `Track`s and `Via`s for `net_p` and `net_n` directly, bypassing `0.25 mm` grid quantization.

#### C. Integration into `ShapeRouter` (`crates/pcb-router-shape`)
1. **Net ordering & `RouteUnit`:** Schedule `RouteUnit::DiffPair` ahead of single-ended nets in `ShapeEngine::run_pathfinder` ([`engine/pathfinder.rs:198`](../../crates/pcb-router-shape/src/engine/pathfinder.rs#L198)).
2. **Supertrace A\* search:** Invoke `run_hybrid_c2_astar_with_trunks_observed` with `active_w = 2*w + g`, `via_diam = via_pitch + via_d`, and a pair-aware static/dynamic exemption `(net_p, net_n)` (only 2-line change in `check_segment_static_counted` and `PathFinderDynamicEvaluator` to accept an optional `mate_net: Option<NetId>`).
3. **Expanded dynamic insertion & intra-pair clearance:** Upon committing the centerline path, expand to exact P/N `Track`s and matched `Via`s and insert them into `CoarseBinGrid` under their true `net_p` and `net_n` IDs. Update `detect_dynamic_conflicts` ([`congestion.rs`](../../crates/pcb-router-shape/src/congestion.rs)) so `net_p <-> net_n` segments are checked against `diff_pair_gap` (instead of `effective_clearance`) and `net_p <-> net_n` vias against `diff_pair_via_gap`.
4. **Post-optimization guard:** In `ShapeEngine::run_post_optimization` ([`post_opt.rs:750`](../../crates/pcb-router-shape/src/engine/pathfinder.rs#L750)), exclude differential-pair nets from independent single-net Stage 1 shortcutting, Stage 2 via minimization, and Stage 3 `run_trace_spreading_pass` (otherwise independent spreading or shortcutting would break coupling!). Either skip them or run cleanup on the centerline prior to expansion.

---

## 3. Q2: Asymmetric Pad Entry/Exit & Matched-Pair Via Transitions

### 3.1 Asymmetric Pad Entry/Exit (Coupled Handoff Portals)

Real boards (including `fixtures/kicad/micropetal_uno_r3.kicad_pcb`, where USB pairs `Net-(U5-IO1)`/`Net-(U5-IO2)` and `/PA11`/`/PA12` traverse fine-pitch SMD IC pins, ESD diodes, and series resistors) rarely have pads spaced at the exact coupled pitch $w + g$. Pads may be:
- Wider-pitched than $w + g$ (e.g., 1.27 mm / 2.54 mm connector or SOT/SOIC pins vs. 0.35 mm coupled pitch).
- Narrower-pitched than $w + g$ (e.g., 0.4–0.5 mm QFN/USB-C pins requiring ADR-0014 **Neckdown** escape stubs).
- Offset/staggered, rotated, or on opposite sides of a footprint.
- Polarity-swapped between source and destination footprints.

**Recommended Breakout / Gather Algorithm (shared concept across both engines):**
1. **Single-pad escape first:** Reuse each engine's existing ADR-0014 escape solver (`resolve_pad_entries_for_pad` in [`crates/pcb-router-grid/src/astar/entries.rs:238`](../../crates/pcb-router-grid/src/astar/entries.rs#L238); `compute_pad_escapes` in [`crates/pcb-router-shape/src/escape.rs:58`](../../crates/pcb-router-shape/src/escape.rs#L58)) to obtain statically legal escape points $(E_P, E_N)$ on shared routable layers (preserving **Neckdown** width ladders down to the **DRC Floor** when pads are too tight for target diff-pair width).
2. **Candidate Coupled Handoff Portal synthesis:** For each shared routable layer $l$ and each of the 8 octilinear headings $d \in \text{DIRS8}$:
   - Project a portal centerline point $C$ forward from the midpoint of $(E_P, E_N)$ along $d$ at 1–3 short gather distances (e.g., $d_{\text{gather}} \in \{\text{min\_gather}, 0.5\text{ mm}, 1.0\text{ mm}\}$ capped by `max_uncoupled_length`).
   - Place the two portal landing points at $C_P = C + \text{pol} \cdot \hat{n}_d \cdot \frac{w+g}{2}$ and $C_N = C - \text{pol} \cdot \hat{n}_d \cdot \frac{w+g}{2}$, choosing polarity $\text{pol} \in \{+1, -1\}$ so $E_P \to C_P$ and $E_N \to C_N$ do **not** cross.
   - Connect $E_P \to C_P$ and $E_N \to C_N$ using 1- or 2-segment strictly octilinear gather stubs, verifying:
     - Each stub clears all static obstacles (pads, keepouts, board margin, locked copper) at its width.
     - The two gather stubs do not cross and maintain $\ge \min(g, c_{\text{floor}})$ **Edge-to-Edge Clearance** from each other.
     - The coupled corridor cross-section of width $W_{\text{eff}} = 2w + g$ is statically legal at $C$.
     - Uncoupled stub length $\le \text{max\_uncoupled\_length}$ (from `.kicad_dru` / rule config, if specified).
3. **1-bit Polarity Matching in Centerline Search:**
   - Each source portal and target portal carries its polarity bit (`P` on left vs. right of outgoing/incoming heading).
   - Multi-source / multi-target centerline A\* only accepts a target portal whose polarity matches the arriving centerline's polarity (if a footprint is flipped $180^\circ$, the router naturally approaches the opposite-heading portal around the pads, or uses a legal layer-swap via pair when no planar approach exists).
   - Any length difference $|L(\text{stub}_P) - L(\text{stub}_N)|$ from asymmetric pads is passed forward to the meander tuner to be compensated as close to the asymmetric end as legal space permits.

### 3.2 Matched-Pair Via Transitions & `PourPipeline` Return-Path Via Interaction

#### A. Matched-Pair Via Geometry & Symmetry
When a differential pair changes layers from $l_a$ to $l_b$ at centerline node $C$ with travel heading $d$:
1. **Symmetric perpendicular placement:** Place vias $V_P, V_N$ symmetrically perpendicular to $d$:
   $$V_P = C + \text{pol}\cdot \hat{n}_d \cdot \frac{p_{\text{via}}}{2}, \qquad V_N = C - \text{pol}\cdot \hat{n}_d \cdot \frac{p_{\text{via}}}{2}$$
   where the required center-to-center via pitch is:
   $$p_{\text{via}} = \max\!\left(d_{\text{via}} + g_{\text{via}},\; d_{\text{drill}} + c_{\text{h2h}},\; d_{\text{via}} + c_{\text{min}}\right)$$
   with $g_{\text{via}}$ = `diff_pair_via_gap` (defaulting to `diff_pair_gap` when unset), $c_{\text{h2h}}$ = `min_hole_to_hole`, and $c_{\text{min}}$ = intra-pair copper clearance floor.
2. **Symmetric $45^\circ$ flare & taper:** Since $p_{\text{via}} > w + g$ in almost all real stackups (e.g., $d_{\text{via}} = 0.60\text{ mm}, g_{\text{via}} = 0.25\text{ mm} \Rightarrow p_{\text{via}} = 0.85\text{ mm}$ vs. $w + g = 0.35\text{ mm}$), flare both tracks symmetrically outward at $\pm 45^\circ$ by $\Delta y = (p_{\text{via}} - (w+g))/2$ before the vias and taper symmetrically back at $\mp 45^\circ$ after the vias. This preserves **exact zero added intra-pair skew** across the layer transition.
3. **Coupled layer-change cost & layer bias:** Charge `via_cost` for the pair transition as a single coupled move (`2 × via_cost` or a configurable `diff_pair_via_cost`) so differential pairs strongly prefer staying on a single layer unless blocked; never permit one leg to transition layers alone.
4. **Via-span verification:** Both $V_P$ and $V_N$ must pass full static + dynamic via legality (`check_via_static_counted` / `is_via_cell_blocked`) across `0..=nl-1` (for **Through-Vias**) or `lo..=hi` (for **Blind/Buried Vias**).

#### B. Interaction with `PourPipeline` Return-Path Vias & Anti-Pad Web Penalties
Auditing [`crates/pcb-pour/src/emi/return_path.rs`](../../crates/pcb-pour/src/emi/return_path.rs) and [`crates/pcb-router-grid/src/pour_penalties.rs`](../../crates/pcb-router-grid/src/pour_penalties.rs) reveals **two concrete interactions** that must be accounted for in [#436](https://github.com/domesticmouse/pcb-router-rs/issues/436) / [#437](https://github.com/domesticmouse/pcb-router-rs/issues/437):

1. **Asymmetric single Return-Path Via placement under greedy cluster sharing:**
   - `run_return_path_pass` ([`return_path.rs:126-251`](../../crates/pcb-pour/src/emi/return_path.rs#L126-L251)) loops over every baseline signal **Through-Via**, creates a `ReturnPathTask` per `(via, ref_net)`, sorts tasks deterministically by `(x, y, ref_net, sig_net)`, and checks `has_same_net_contact_within(..., max_dist_f + 1.0, ...)` before placing a new **Return-Path Via**.
   - Because $V_P$ and $V_N$ are only $\sim 0.85\text{–}1.2\text{ mm}$ apart while `ReturnPathStitchConfig::max_distance` is typically `2.0–3.0 mm`, `run_return_path_pass` places **one** **Return-Path Via** next to whichever of $V_P$ or $V_N$ sorts first, and then **suppresses** a Return-Path Via for the mate via greedy cluster sharing.
   - **Recommended mitigation (lightweight, high-SI value):** In `run_return_path_pass`, recognize matched diff-pair via pairs (either via `board.diff_pairs` metadata or paired same-pair vias within $2\,p_{\text{via}}$) and either:
     - Place a **symmetric flanking pair** of **Return-Path Vias** at equal distance from $V_P$ and $V_N$ along the via-pair axis (best for 4+ layer high-speed boards), or
     - Place a **centered Return-Path Via** on the perpendicular bisector of $(V_P, V_N)$ (equidistant to both $V_P$ and $V_N$, zero common-mode skew, half the via count).
2. **`antipad_web_cost` self-penalty on `Power` layers:**
   - Both `GridRouter` (`AntipadWebGrid`) and `ShapeRouter` (`PourPenalties::antipad_web_cost`) penalize placing a via close enough to another via that the **Anti-Pad** clearance cutout on a `Power` layer breaks `zone.min_thickness` copper web.
   - For a differential via pair $(V_P, V_N)$, merged **Anti-Pads** on reference planes are electrically beneficial (reducing parasitic via capacitance) and unavoidable at normal `diff_pair_via_gap`. Therefore, `antipad_web_cost` must only penalize $(V_P, V_N)$ against *foreign* vias, never $V_P$ against $V_N$.

---

## 4. Q3: Length & Intra-Pair Skew Meander/Trombone Tuning Architecture

### 4.1 Shared Post-Route Pass vs. Per-Router Integration, and `PourPipeline` Placement

| Dimension | Shared Post-Route Pass (`crates/pcb-tune`) Before `PourPipeline` Stage 2 | Per-Router Integrated Pass (Inside `GridRouter` & `ShapeRouter`) | Post-Pour Pass (After `PourPipeline` Stage 4) |
| :--- | :--- | :--- | :--- |
| **Code Reuse & Maintenance** | **Single implementation** (~800–1,200 LOC) shared across `GridRouter`, `ShapeRouter`, and future engines; depends only on `pcb-core`. | Duplicated twice; `GridRouter` and `ShapeRouter` diverge in meander geometry & DRC quality. | Single implementation, but must re-run `pcb-pour` after every edit. |
| **Continuous Precision on `GridRouter`** | **Exact `Nm(i64)` amplitudes.** Solves $\le 0.05\text{ mm}$ intra-pair skew cleanly without `0.25 mm` grid quantization error. | Constrained to `0.25 mm` pitch unless an off-grid continuous geometry subsystem is built inside `pcb-router-grid` anyway. | Continuous, but fights already-poured copper islands. |
| **Interaction with `PourPipeline`** | **Optimal.** Runs between Stage 1 (signal routing) and Stage 2 (`PourContext::fill_initial`, [`pipeline.rs:316`](../../crates/pcb-pour/src/pipeline.rs#L316)). Pours flow naturally around tuned meanders with zero extra refill passes. | Runs inside Stage 1 (also pre-pour), which is good for pours, but duplicates code. | **Poor.** Carves into filled zones, invalidates thermals/dead-copper pruning, forces full refill + re-stitching loop. |
| **Coupling with Tier-3 Recovery** | Mark tuned diff-pair & length-matched tracks immutable during `recover_tier3_bounded_ripup` ([`pipeline.rs:517`](../../crates/pcb-pour/src/pipeline.rs#L517)) so recovery cannot break tuned lengths. | Same lock needed if `PourPipeline` runs Tier-3 recovery. | Runs after recovery, but requires refill. |

**Recommendation:** Implement meander/trombone tuning as a **shared, deterministic, `Send + Sync` post-route pass in a dedicated crate `crates/pcb-tune`** (depending only on `pcb-core`, `#![forbid(unsafe_code)]`), exposed both as:
1. A standalone `tune_solution(board, &mut solution, &TuneConfig)` function invoked inside `PourPipeline::route_observed` immediately after Stage 1 (`self.inner.route_seeded_observed`) and before Stage 2 (`ctx.fill_initial`), and
2. A composable `TuningRouter<R>` wrapper (implementing `Router` and `SeededRouter`) for boards with `board.zones.is_empty()` where `PourPipeline` short-circuits ([`pipeline.rs:223`](../../crates/pcb-pour/src/pipeline.rs#L223)).

This keeps `pcb-core` lean and zero-dependency (preserving ADR-0013 Tier 1) while guaranteeing identical length/skew compliance across both routing engines.

### 4.2 Tuning Order & Two-Level Meander Strategy

Following Ozdal & Wong (IEEE TCAD) and KiCad `PNS::DP_MEANDER_PLACER` / `PNS::MEANDER_PLACER`:
1. **Level 1 — Intra-pair skew (phase) matching first:**
   - Measure total electrical length of $P$ and $N$ (sum of segment lengths + via barrel Z-height if configured in [#433](https://github.com/domesticmouse/pcb-router-rs/issues/433)/[#434](https://github.com/domesticmouse/pcb-router-rs/issues/434)).
   - For the shorter leg, compute deficit $\Delta L_{\text{skew}} = L_{\text{long}} - L_{\text{short}}$.
   - Prioritize inserting a small **single-sided phase-matching bump** (chamfered sawtooth / single U-bump) on the shorter leg **as close as possible to the source of skew** (the asymmetric pad breakout or bend), outward away from the mate track so intra-pair gap only widens locally and never drops below `diff_pair_gap`.
   - If the deficit exceeds a single bump's legal amplitude, distribute multiple low-amplitude bumps along straight coupled runs.
2. **Level 2 — Coupled pair & multi-net / net-group length matching second:**
   - Once intra-pair skew is within tolerance, match the pair (moving **both** P and N together as a coupled trombone of corridor width $2w + g$, keeping their relative lengths matched by using balanced left/right or symmetric-return serpentines!) or single-ended net-group members up to the target length $L_{\text{target}}$ (either explicit `min_length..=max_length` or `max(group_lengths)` bounded by `max_skew`).
   - Allocate meander space greedily across the longest unobstructed straight segments on each net, computing exact required amplitude $A$ analytically for each chamfered trombone tooth so final length lands within $< 1\text{ µm}$ of target.

### 4.3 Geometric Primitives & Corner Style: $45^\circ$-Chamfered Octilinear vs. Arcs

| Aspect | $45^\circ$-Chamfered Octilinear Trombone (`Track` Capsules) | Tessellated Arcs (`Track` Polyline) | Native `ArcTrack` Primitive |
| :--- | :--- | :--- | :--- |
| **`pcb-core` / `pcb-drc` / `pcb-io` Schema Impact** | **Zero.** Uses existing `Track` (`Segment` + round caps); `pcb-drc`, `pcb-pour`, `pcb-svg`, and KiCad export work unmodified. | Zero schema change, but inflates segment count $8\text{–}16\times$ per meander bend. | High: requires new primitive across `pcb-core`, `pcb-drc`, `pcb-pour`, `pcb-io`, `pcb-svg`. |
| **Exact Length Formula** | Closed-form exact `i64`/`f64`: a single chamfered U-bump of amplitude $A$, corner chamfer $c$, and tooth width $W$ adds $\Delta L = 2(A - 2c + \sqrt{2}\,c) = 2A - 2(2-\sqrt{2})c$. | Depends on chord sagitta approximation; rounding accumulates across segments. | Exact circular arc length, but high implementation cost. |
| **`CopperSliver` Safety ([`slivers.rs`](../../crates/pcb-drc/src/zones/slivers.rs))** | **Guaranteed clean.** All bends are $135^\circ$ (never $< 20^\circ$); with tooth spacing $s \ge \max(c_{\text{eff}}, 2w)$, adjacent capsules never form acute convex copper tips. | Short chords tangent to pads or pour edges can create $< 20^\circ$ sliver warnings after `i_overlay` union. | Clean after polygonization, if spacing is sufficient. |
| **KiCad Round-Trip** | Clean native `(segment ...)` export; Map [#429](https://github.com/domesticmouse/pcb-router-rs/issues/429) explicitly marks `(generator "tuning_pattern")` out of scope. | Noisy multi-segment export. | Clean `(arc ...)`, but unnecessary for USB/SPI/DDR targets. |

**Recommendation:** Use **exact integer `Nm(i64)` $45^\circ$-chamfered octilinear meanders** (`Track` segments with `is_octilinear == true`, corner chamfer $c \ge w$, interior bend angle $135^\circ$).

### 4.4 Obstacle/Keepout Queries, Copper Sliver Avoidance, and Reference Plane Void Avoidance

1. **Obstacle & Keepout Clearance Queries:**
   - Construct an ephemeral spatial index over `board` (pads, keepouts, copper graphics, board outline/cutouts via `pcb_core::spatial::AabbTree`) and live routed `tracks`/`vias` (per-layer `AabbTree` + amortized append tail, mirroring `DynamicCopperIndex` in [`crates/pcb-pour/src/legality.rs:92`](../../crates/pcb-pour/src/legality.rs#L92)).
   - Validate every candidate meander segment via `pcb_core::legality` (`check_track_track`, `check_track_pad`, `check_track_via`, `check_track_keepout`, `check_track_copper_graphic`, `check_board_edge_margin`) using `LegalityMargin::pour(0)` (`+16.0 nm` conservative margin).
   - **Self-clearance check:** Every new meander segment must also clear all *non-adjacent* segments of the **same net** by at least $s_{\min} = \max(c_{\text{eff}}, 2w)$ (preferring $3w$ for high-speed self-crosstalk reduction), and for single-sided diff-pair phase bumps must clear the mate net by at least `diff_pair_gap`.
   - Use binary search on trombone amplitude $A \in [A_{\min}, A_{\max}]$ along each candidate host segment to find the maximal legal amplitude in $O(\log(A_{\max}/\epsilon))$ legality probes (~6–8 probes per tooth!).
2. **Copper Sliver Avoidance ([`crates/pcb-drc/src/zones/slivers.rs`](../../crates/pcb-drc/src/zones/slivers.rs)):**
   - `check_copper_slivers` flags unioned copper tips with angle $< 20.0^\circ$ (`SLIVER_ANGLE_TOLERANCE_DEG`) and chord $> 0.08\text{ mm}$ (`SLIVER_WIDTH_TOLERANCE_NM`).
   - Enforcing $135^\circ$ chamfered corners ($c \ge w$), minimum tooth spacing $s \ge \max(c_{\text{eff}}, 2w)$, and an endpoint setback $\ge w + c_{\text{eff}}$ from any pad, via, or T-junction guarantees that neither the tracks themselves nor the surrounding Stage-2 copper pours can form $< 20^\circ$ acute copper wedges.
3. **Reference Plane Void & Split Plane Crossing Avoidance ([`crates/pcb-drc/src/zones/reference_planes.rs`](../../crates/pcb-drc/src/zones/reference_planes.rs)):**
   - `check_reference_planes` maps each signal layer to its nearest adjacent poured layer (`LayerRole::Power` preferred on ties) and flags samples $> 0.5\text{ mm}$ from poured copper (`ReferencePlaneVoid`) or tracks crossing between two different poured nets with $\ge 2.0\text{ mm}$ runs on each side (`ReferencePlaneSplitCrossing`).
   - Because `pcb-tune` runs before Stage 2 pour fill, it inspects `board.zones` (**Zone Outlines**) using the exact same nearest-adjacent-layer mapping as `check_reference_planes`:
     - Determine the host segment's reference `ZoneOutline` net $N_{\text{ref}}$ on the nearest adjacent poured layer (if any).
     - Reject any candidate meander bump whose vertices exit $N_{\text{ref}}$'s `ZoneOutline` (or cross into a different net's `ZoneOutline` on a **Split Plane**) using `IndexedPolygon::contains_point`.
     - Prefer placing meanders away from clusters of foreign through-vias (whose **Anti-Pads** perforate the adjacent **Reference Plane**).

---

## 5. Concrete Recommendations for Downstream Decisions

- **For [#436](https://github.com/domesticmouse/pcb-router-rs/issues/436) (Coupled differential-pair routing architecture):**
  1. Adopt **Centerline / Virtual-Supertrace Corridor Search ($W_{\text{eff}} = 2w + g$) + Exact Integer Octilinear Dual-Track Expansion** in both `pcb-router-grid` and `pcb-router-shape`.
  2. Schedule differential pairs as atomic `RouteUnit::DiffPair`s **before** single-ended nets in both engines' PathFinder loops; rip up and reroute `(net_p, net_n)` together.
  3. Synthesize **Coupled Handoff Portals** (with 1-bit polarity tracking and ADR-0014 **Neckdown** escape reuse) for asymmetric pad entry/exit, bounded by `max_uncoupled_length`.
  4. Emit symmetric perpendicular **matched-pair via transitions** with $\pm 45^\circ$ flare/taper stubs respecting `diff_pair_via_gap`, exempt mate vias from `antipad_web_cost`, and guard `ShapeEngine::run_post_optimization` against decoupling diff-pair tracks.
- **For [#437](https://github.com/domesticmouse/pcb-router-rs/issues/437) (Shared length/skew meander tuning architecture & `PourPipeline` integration):**
  1. Create a dedicated, zero-`unsafe` **`crates/pcb-tune`** crate (depending only on `pcb-core`) implementing two-level tuning (intra-pair skew bumps first, then coupled-pair / net-group length trombones) using exact `Nm(i64)` $45^\circ$-chamfered octilinear `Track` segments.
  2. Run `pcb-tune` **between `PourPipeline` Stage 1 (signal routing) and Stage 2 (`fill_initial`)**, and via a composable `TuningRouter<R>` wrapper when `board.zones.is_empty()`. Lock tuned diff-pair/length-matched tracks during Stage 3 Tier-3 recovery.
  3. Validate every meander candidate with `pcb_core::legality` (`LegalityMargin::pour(0)`), enforce $s \ge \max(c_{\text{eff}}, 2w)$ and $c \ge w$ for **Copper Sliver** safety, and enforce adjacent-layer **Zone Outline** containment for **Reference Plane** continuity.
  4. Enhance `PourPipeline` Stage 3b (`run_return_path_pass` in [`crates/pcb-pour/src/emi/return_path.rs`](../../crates/pcb-pour/src/emi/return_path.rs)) to recognize diff-pair via pairs and place centered or symmetric-flanking **Return-Path Vias** instead of asymmetric single-via cluster sharing.
