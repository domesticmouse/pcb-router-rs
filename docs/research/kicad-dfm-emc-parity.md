# KiCad 10 DFM/EMC Diagnostic Definitions and `/kicad` `VP-001` Parity

- **Date:** 2026-12-30
- **Tracking:** [#314](https://github.com/domesticmouse/pcb-router-rs/issues/314) (Part of [#311](https://github.com/domesticmouse/pcb-router-rs/issues/311); unblocks [#318](https://github.com/domesticmouse/pcb-router-rs/issues/318) and [#319](https://github.com/domesticmouse/pcb-router-rs/issues/319))
- **Primary sources verified:**
  - KiCad 10.0 upstream C++ source (`gitlab.com/kicad/code/kicad`, branch `10.0`): `pcbnew/drc/drc_test_provider_connectivity.cpp`, `pcbnew/connectivity/connectivity_data.cpp`, `pcbnew/drc/drc_test_provider_sliver_checker.cpp`, `common/advanced_config.cpp`, `pcbnew/board_design_settings.cpp`, `pcbnew/pcb_io/kicad_sexpr/pcb_io_kicad_sexpr.cpp`
  - Local `kicad-cli 10.0.1` empirical DRC probes on minimal synthetic boards
  - `/kicad` & `/emc` analyzer scripts (`~/.gemini/config/skills/kicad/scripts/pcb/{copper,reader,routing,pipeline}.py`, `~/.gemini/config/skills/emc/scripts/emc_rules.py`, `~/.gemini/config/skills/emc/references/pcb-emc-rules.md`)
  - Repo crates: [`crates/pcb-core/src/board/types.rs`](../../crates/pcb-core/src/board/types.rs), [`crates/pcb-core/src/board.rs`](../../crates/pcb-core/src/board.rs), [`crates/pcb-core/src/solution.rs`](../../crates/pcb-core/src/solution.rs), [`crates/pcb-drc/src/lib.rs`](../../crates/pcb-drc/src/lib.rs), [`crates/pcb-drc/src/checks.rs`](../../crates/pcb-drc/src/checks.rs), [`crates/pcb-drc/src/zones.rs`](../../crates/pcb-drc/src/zones.rs), [`crates/pcb-io/src/kicad/elements.rs`](../../crates/pcb-io/src/kicad/elements.rs), [`crates/pcb-io/src/kicad/rules.rs`](../../crates/pcb-io/src/kicad/rules.rs), [`fixtures/kicad/combined_unit.kicad_pro`](../../fixtures/kicad/combined_unit.kicad_pro)

---

## Summary of Findings

| Topic | Key Primary-Source Finding | Implication for `pcb-router-rs` |
|---|---|---|
| **1. `VP-001` (Via-in-Pad & Tenting)** | KiCad 10 encodes board-level and per-via `(tenting ...)`, `(covering ...)`, `(plugging ...)`, `(capping ...)`, `(filling ...)` and pad `(property pad_prop_heatsink)`. `/kicad` `VP-001` skips heatsink/thermal pads (handled by `TV-001`) and warns whenever a via is untented OR exposed by the pad's own solder-mask opening. | Split `Pad::name` into structured `refdes` + `pad_number`, add optional pad fabrication role (`heatsink` / `bga` / `testpoint` / etc.) + mask-opening flag, and replace global `allow_via_in_pad` with granular thermal-pad vs. signal-pad + via tenting/filling awareness. |
| **2. `track_dangling` & `via_dangling`** | Both default to `warning`. `track_dangling` checks that each segment/arc endpoint collides (radius `width/2`) with a distinct connected item (or both endpoints lie in a same-net filled zone, or both lie under a pad/via when `aIgnoreTracksInPads=true`). `via_dangling` fires when a non-zero-net via has connected items on `<= 1` copper layer (zones count; `(free yes)` does not exempt it; no-net isolated vias do not fire). | Straightforward to implement in `pcb-drc` reusing existing connectivity/spatial indices; default `Severity::Warning`. |
| **3. `copper_sliver`** | Defaults to `warning`. **No threshold parameters exist in `.kicad_pro`** — only `rule_severities.copper_sliver`. Thresholds live in KiCad's global `kicad_advanced` config (`DRCSliverAngleTolerance = 20.0°`, `DRCSliverWidthTolerance = 0.08 mm`, `DRCSliverMinimumLength = 0.0008 mm`). Operates on the **per-layer simplified union of ALL copper** (zones + tracks + pads + vias + copper shapes), testing **outer contours with `ptCount > 5`** for **convex** acute copper tips (`angle < 20°`, chord `> 0.08 mm`). Does **not** fire on concave track-junction notches. | Must decide in #319 whether to match KiCad's exact convex-tip polygon checker on unioned layer copper (with configurable defaults `20°` / `0.08 mm`) or also include narrow-neck morphological checks. |
| **4. Reference-Plane Split Crossings (`GP-001`)** | `/kicad` `analyze_return_path_continuity` samples signal traces every `2.0 mm` against the nearest copper layer carrying GND/power zone fills (selected by thinnest dielectric in stackup), crediting `0.5 mm` radius + via antipads. `emc_rules.py` flags coverage `< 95%` (`error` `< 80%` or `< 95%` on HS/clock; `warning` `80–95%`) and separately flags HS/clock reference-plane net changes (`>= 2 mm` run each side, unbridged within `5 mm` by a 2-net cap). | `pcb-core::Board` already has ordered `layers: Vec<Layer>` with `LayerRole` and `RoutingSolution::zones: Vec<FilledZone>` (hole-aware `FilledPolygon`), but lacks dielectric stackup thicknesses and net-role metadata (`is_ground`/`is_power`/`is_high_speed`). |

---

## 1. `VP-001` (Via-in-Pad & Via Tenting)

### 1.1 Distinguishing Exposed Thermal Pads from Fine-Pitch SMD Signal Pads

In KiCad 10 and `/kicad`, exposed thermal pads are separated from fine-pitch SMD signal pads by **two complementary mechanisms**:

1. **Explicit KiCad pad fabrication property (`pad_prop_heatsink`)**
   - In KiCad 10 (`pcbnew/pcb_io/kicad_sexpr/pcb_io_kicad_sexpr.cpp`, lines 1674–1689), a pad can carry `(property <prop>)` with one of: `pad_prop_bga`, `pad_prop_fiducial_glob`, `pad_prop_fiducial_loc`, `pad_prop_testpoint`, `pad_prop_heatsink`, `pad_prop_castellated`, `pad_prop_mechanical`, `pad_prop_pressfit` (or `none`).
   - `/kicad` `pcb/copper.py` (`analyze_via_in_pad`, lines 1323–1332) unconditionally skips any pad with `pad.get("_property") == "pad_prop_heatsink"`, treating vias in it as intentional.
2. **Geometric + net heuristic (`_find_thermal_pads` in `pcb/copper.py`, lines 92–168)**
   - Used by `analyze_thermal_pad_vias` (`TV-001`), whose `(component, pad_number)` pairs are passed into `analyze_via_in_pad` (`VP-001`) as an exclusion set (`pcb/pipeline.py`, lines 560–564).
   - A pad on a footprint with `>= 3` pads (excluding reference prefixes `BT`, `TP`, `J`, and `dnp`/`board_only` footprints) is classified as a thermal pad when **all** of the following hold:
     - `pad.type == "smd"` and has at least one `*.Cu` layer (excludes paste-only apertures).
     - `is_ep` is true if `pad_number in ("0", "EP", "")` OR `area >= 3.0 * median_other_pad_area` (catches DFN/QFN footprints that number the center pad as `N+1`).
     - Size gate: `(is_ep and area >= 2.0 mm²)` OR `area > 6.0 mm²`.
     - Relative size gate: `area >= 2.0 * mean_smd_pad_area`.
     - Net gate: assigned to a non-zero net; if not `is_ep`, the net must be a ground or power net (`GND`, `VSS`, `AGND`, `DGND`, `PGND`, `VCC`, `VDD`, `VBUS`, `+...`, `V+...`).

### 1.2 How `.kicad_pcb` Encodes Via Tenting, Filling, Capping, and Solder Mask Overrides

Verified directly in KiCad 10.0 `pcbnew/pcb_io/kicad_sexpr/pcb_io_kicad_sexpr.cpp` (lines 589–606, 2072–2081, 2743–2787) and `/kicad` `pcb/reader.py` (`_front_back`, `board_via_tenting`, `extract_vias`, lines 1298–1437):

- **Board-level defaults under `(setup ...)`**:
  - `(tenting (front yes|no) (back yes|no))` — KiCad 10 nested boolean form (KiCad 9 also wrote flat `(tenting front back)` or `(tenting none)`). Board default when omitted is **tented on both sides** (`front = true, back = true`). Legacy KiCad <= 8 used `(pcbplotparams ... (viasonmask true|false))` (inverted: `viasonmask false` = tented).
  - KiCad 10 also serializes IPC-4761 via protection defaults under `(setup ...)`:
    - `(covering (front yes|no) (back yes|no))`
    - `(plugging (front yes|no) (back yes|no))`
    - `(capping yes|no)`
    - `(filling yes|no)`
- **Per-via overrides inside `(via ...)`** (using `FormatOptBool`: omitted = inherit board default):
  - `(tenting (front yes|no) (back yes|no))` (or KiCad 9 flat `(tenting front back)` / `(tenting none)`, where `none` means "inherit board default" in KiCad 10, not "untented").
  - `(covering (front yes|no) (back yes|no))`
  - `(plugging (front yes|no) (back yes|no))`
  - `(capping yes|no)`
  - `(filling yes|no)`
- **Pad-level solder-mask opening interaction** (`pcb/copper.py`, `_via_open_sides` and `_mask_opening_size`, lines 14–27, 83–89):
  - **Crucial KiCad fabrication rule:** A pad's own solder-mask aperture (`F.Mask` / `B.Mask` / `*.Mask` / `F&B.Mask` in pad `(layers ...)`, sized by `pad_size + 2 * solder_mask_margin`) **uncovers any via inside it on that side regardless of the via's `(tenting ...)` setting**.
  - Therefore, in `/kicad` `VP-001` (`analyze_via_in_pad`, lines 1344–1379):
    - `by_pad = _via_exposed_by_pad(via, pad_layers)` — true whenever the via's layer span reaches `F.Cu` (or `B.Cu`) AND the pad opens `F.Mask` (or `B.Mask`).
    - **Severity `warning`** when `by_pad` is true ("exposed by the pad's mask opening — fill and cap") OR `not tented` ("untented — fill and cap or tent").
    - **Severity `info`** only when `not by_pad` AND `tented`.
  - Note: `/kicad` `VP-001` does not yet exempt IPC-4761 VII filled-and-capped vias (`(filling yes)` + `(capping yes)`), though KiCad 10 now stores both flags explicitly on `(via ...)` and `(setup ...)`.

### 1.3 Structured Pad Metadata Needed in `pcb-core` / `pcb-io`

Currently [`pcb_core::Pad`](../../crates/pcb-core/src/board/types.rs#L224-L248) stores only a flattened `name: String` (`"U1.1"`), with no footprint grouping, pad number, fabrication property, mask-layer flag, or courtyard/silkscreen metadata. [`pcb_drc::checks`](../../crates/pcb-drc/src/checks.rs#L563-L586) checks a single global `board.rules.allow_via_in_pad: bool` and emits `Severity::Error` (`ViolationKind::ViaInPad`) on any same-net SMD pad overlap.

To classify thermal pads vs. fine-pitch SMD signal pads reliably and enable `/kicad` `VP-001` parity:

- **Required (minimum for thermal vs. signal classification & `VP-001`):**
  - Structured pad identity: `refdes: String` (or `footprint_ref`) + `pad_number: String` — needed to group sibling pads of the same footprint (for `>= 3` pads, median/mean pad area ratios, and `pad_number in ("0", "EP", "")` detection) without fragile string splitting on `"."`.
  - Optional pad fabrication property (e.g., `PadProperty::Heatsink | Bga | TestPoint | Fiducial | ...`) parsed from KiCad `(pad ... (property pad_prop_*))`.
  - Pad solder-mask opening presence per outer side (e.g., `has_front_mask: bool`, `has_back_mask: bool` or `mask_layers` + optional `solder_mask_margin: Option<Nm>`) so `pcb-drc` knows whether the pad exposes an interior via.
  - Via protection flags on [`pcb_core::Via`](../../crates/pcb-core/src/solution.rs#L31-L45) (or board defaults + per-via override): `tented_front`, `tented_back`, `filled`, `capped` (IPC-4761 VII).
- **Optional (not required for `VP-001`, only for placement/silkscreen checks):**
  - Footprint courtyard (`F.CrtYd` / `B.CrtYd`) and silkscreen (`F.SilkS` / `B.SilkS`) are **not** used by `_find_thermal_pads` or `VP-001`. They are only needed if `pcb-drc` later implements `courtyards_overlap` or `SK-001` (silk-over-pad).

---

## 2. `track_dangling` and `via_dangling`

Verified against KiCad 10.0 `pcbnew/drc/drc_test_provider_connectivity.cpp` (lines 51–113), `pcbnew/connectivity/connectivity_data.cpp` (`CONNECTIVITY_DATA::TestTrackEndpointDangling`), `pcbnew/board_design_settings.cpp` (lines 178–179), and empirical `kicad-cli 10.0.1` runs.

### 2.1 Default Severities

From `pcbnew/board_design_settings.cpp` (lines 178–179) and confirmed in [`fixtures/kicad/combined_unit.kicad_pro`](../../fixtures/kicad/combined_unit.kicad_pro#L112-L122):
- `track_dangling` (`DRCE_DANGLING_TRACK`): **`warning`** (`"Track has unconnected end"`)
- `via_dangling` (`DRCE_DANGLING_VIA`): **`warning`** (`"Via is not connected or connected on only one layer"`)

### 2.2 Exact KiCad 10 DRC Conditions for `track_dangling`

Applies to both straight segments (`PCB_TRACE_T`) and arcs (`PCB_ARC_T`) via `TestTrackEndpointDangling(track, aIgnoreTracksInPads=true, &pos)`:

1. For each item `item` in `citem->ConnectedItems()` (same-net connectivity graph neighbors on the track's layer), test collision of the track's `start` and `end` points with circle radius `accuracy = round(track.width / 2.0)`:
   - For a **filled zone** (`ZONE*`), tests against the zone's filled-polygon R-tree (`m_CopperZoneRTreeCache`) on `track.layer`.
   - For **pads, vias, other tracks, arcs, copper graphics**, tests `item->GetEffectiveShape(layer)->Collide(endpoint, accuracy)`.
2. **Simultaneous `hitStart && hitEnd` (short segment inside one item):**
   - If `item` is a **zone**: immediately returns `false` (**not dangling** — even if both ends terminate inside a same-net pour without touching any pad/via). Empirically confirmed (`D1_track_both_ends_in_zone`: 0 violations).
   - If `item` is a **pad or via** and `aIgnoreTracksInPads == true` (DRC always passes `true`): immediately returns `false` (**not dangling**).
   - Otherwise (e.g., overlapping another track): credits only the closer endpoint (`start_count++` or `end_count++`), preventing a single neighbor from satisfying both ends of a short stub.
3. **Single-end hits:** `hitStart` increments `start_count`; `hitEnd` increments `end_count`.
4. **Result:** Dangling (`true`) iff `start_count == 0 || end_count == 0`. Reported location `pos` is `start` if `start_count == 0`, else `end`.
5. **Empirical edge cases confirmed on `kicad-cli 10.0.1`:**
   - **Same-net filled zone:** A track ending inside a same-net filled zone is **not** dangling (`1b_track_into_same_net_zone`, `D1_track_both_ends_in_zone`: clean).
   - **T-junction vs. overhanging stub:** A track ending on the body of another track is **not** dangling (`1c_track_t_junction`: clean); extending past the junction leaves a free end and **triggers** `track_dangling` (`D5_overhanging_stub`).
   - **Pad edge grazing:** Because collision uses radius `width / 2`, a track whose centerline stops just outside a pad (`0.05 mm` gap with `0.25 mm` track width) still overlaps copper and is **not** dangling (`D3_track_grazing_pad_edge`: clean).
   - **Arcs:** Checked identically to straight segments (`1d_arc_free_end` triggers `track_dangling`).
   - **Teardrops:** In KiCad 10, teardrop zones (`(attr (teardrop ...))`) are `ZONE` objects in the connectivity graph; a track endpoint colliding with a same-net teardrop filled polygon counts as connected (`D2_track_with_teardrop_only`: clean).
   - **Unconnected net (`net ""` / `net 0`):** Still triggers `track_dangling` (`D4_unconnected_net_track_and_via`).

### 2.3 Exact KiCad 10 DRC Conditions for `via_dangling`

Applies to `PCB_VIA_T` in `TestTrackEndpointDangling`:

1. Inspect `citem->ConnectedItems()` (all same-net pads, tracks, arcs, zones, other vias, copper graphics connected to the via):
   - If `connected.empty()`:
     - If `via->GetNetCode() <= 0` (no-net / unconnected via): returns `false` (**not** flagged!). Empirically confirmed (`D4_unconnected_net_track_and_via`: no `via_dangling`).
     - Otherwise: returns `true` (**dangling**). Confirmed (`2a_via_0_layers`).
   - Otherwise, iterate `item` in `connected` (skipping `IS_DELETED`) and track `item->Layer()`:
     - If at least **two distinct copper layers** have connected items, returns `false` (**not dangling**).
     - If all connected items lie on **one** copper layer, returns `true` (**dangling**). Confirmed (`2b_via_1_layer`).
2. **Custom rule suppression:** Unlike `track_dangling`, `DRC_TEST_PROVIDER_CONNECTIVITY` evaluates `VIA_DANGLING_CONSTRAINT` rules (`.kicad_dru`), honoring `(severity ignore)`.
3. **Empirical edge cases confirmed on `kicad-cli 10.0.1`:**
   - **Zones count per layer:** Track on `F.Cu` + zone on `B.Cu` (`2c`), SMD pad on `F.Cu` + zone on `B.Cu` (`2f`), and zone on `F.Cu` + zone on `B.Cu` stitching via (`2d`) all pass cleanly.
   - **`(free yes)` does NOT exempt a via:** A free via connected on only `F.Cu` still triggers `via_dangling` (`2e_via_free_1_layer`).

---

## 3. `copper_sliver`

Verified against KiCad 10.0 `pcbnew/drc/drc_test_provider_sliver_checker.cpp`, `common/advanced_config.cpp` (lines 69–71, 249–251, 421–428), `pcbnew/board_design_settings.cpp` (line 181), and empirical `kicad-cli 10.0.1` runs.

### 3.1 Exact Geometric Definition

`DRC_TEST_PROVIDER_SLIVER_CHECKER::Run()` operates **per copper layer**:

1. **Copper union (`layerPolys[layer]`):** Collects **all** basic copper items on `layer`:
   - Every non-rule-area `ZONE` filled polygon (`zone->GetFill(layer)`).
   - Every other copper item (`segment`, `arc`, `pad`, `via`, copper graphic) via `TransformShapeToPolygon(poly, layer, 0, ARC_LOW_DEF, ERROR_INSIDE)`.
   - Simplifies/unions them into a single `SHAPE_POLY_SET` (`poly.Simplify()`).
2. **Scope of contour walk:** Iterates **only over outer outlines** (`poly.Outline(jj)` — not interior holes) and skips any outline with `ptCount <= 5`.
3. **Vertex-skipping filter:** For each vertex `pt = pts[kk]`, walks backward/forward to find `ptPrior` and `ptAfter` whose `L_inf` distance from `pt` is `>= min_len` (`max(|dx|, |dy|) >= m_SliverMinimumLength`).
4. **Acute convex tip test:**
   - `vPrior = ptPrior - pt`, `vAfter = ptAfter - pt`.
   - Rejects obtuse/right angles: `if (vPrior.Dot(vAfter) <= 0) continue;` (requires angle `< 90°`).
   - Rejects concave notches: `if (!isLocallyInside(prior_index, next_index)) continue;` (requires the chord `ptPrior -> ptAfter` to lie **inside** the copper polygon, i.e., a **convex outward copper wedge/spike**).
   - Computes Law-of-Cosines metric:
     - `arm1 = |vPrior|²`, `arm2 = |vAfter|²`, `opp = |ptAfter - ptPrior|²`
     - `cos_ang = |(opp - arm1 - arm2) / (sqrt(arm1) * sqrt(arm2))| = 2 * |cos(theta)|`
   - Fires `DRCE_COPPER_SLIVER` (`"Copper sliver (<layer>)"`) at `pt` iff:
     1. `cos_ang > 2.0 * cos(angleTolerance)` $\iff$ **`theta < angleTolerance`** (`20.0°` default),
     2. `2.0 - cos_ang > FLT_EPSILON` (excludes degenerate 0° collinear spikes), AND
     3. `opp > widthTolerance²` $\iff$ chord `|ptAfter - ptPrior| > widthTolerance` (`0.08 mm` default).

### 3.2 Threshold Parameters and `.kicad_pro`

- **`.kicad_pro` has NO geometric threshold parameters for `copper_sliver`** (confirmed in [`fixtures/kicad/combined_unit.kicad_pro`](../../fixtures/kicad/combined_unit.kicad_pro#L124-L143) and KiCad source). `.kicad_pro` stores only `board.design_settings.rule_severities.copper_sliver` (default **`warning`**).
- All three geometric thresholds are global KiCad `kicad_advanced` settings (`common/advanced_config.cpp`, lines 249–251, 421–428):
  - `DRCSliverAngleTolerance` (`m_SliverAngleTolerance`): default **`20.0°`** (clamped `1.0..90.0°`)
  - `DRCSliverWidthTolerance` (`m_SliverWidthTolerance`): default **`0.08 mm`** (clamped `0.01..0.25 mm`)
  - `DRCSliverMinimumLength` (`m_SliverMinimumLength`): default **`0.0008 mm`** (`800 nm`, clamped `1e-9..10 mm`)

### 3.3 Poured Zones vs. Acute Track Junctions (Empirically Verified)

- **Applies to:** The **unioned copper** of both poured zones and tracks/pads/vias on each layer.
- **Poured zones:** Convex wedges sharper than `20°` with `> 5` outline vertices and chord `> 0.08 mm` **fire** `copper_sliver`. Empirically verified on `kicad-cli 10.0.1`: 7-vertex zone wedge fired at **15°** and **19°**, and did **not** fire at **20°** or **21°**.
- **Acute track-to-track junctions:** Do **not** fire `copper_sliver` in KiCad 10 (empirically verified from 5° to 45°), because:
  1. The outer corner of a track junction is rounded by the track's round end-cap (no sharp convex vertex), and
  2. The inner acute V-notch between two tracks is **concave** (chord lies outside copper, so `isLocallyInside` returns `false`).
  *(Track acute angles in KiCad 10 are checked separately by `track_angle` if enabled via custom rules, not `copper_sliver`.)*
- **Narrow parallel zone strips (`S3_zone_strip_0.05mm`):** Rectangular parallel necks have 90° corners and do **not** fire `copper_sliver`; KiCad prevents those during zone filling via each zone's `(min_thickness ...)` morphological opening.

---

## 4. Signal Tracks Crossing Splits/Slots in Adjacent Reference Planes

### 4.1 Exact Definition in `/kicad` (`pcb/routing.py`) and `/emc` (`emc_rules.py`)

Split-plane and void-crossing detection is a two-stage pipeline:

1. **Reference Layer Selection (`_build_reference_layer_map` in `pcb/routing.py`, lines 664–716):**
   - Builds the ordered copper stackup from `.kicad_pcb` `(setup (stackup ...))` (or infers an equal-dielectric 1.6 mm FR4 stackup if absent, `pcb/pipeline.py`, lines 113–139).
   - Identifies `ref_idxs`: all zones whose net is a ground net (`is_ground_name`) or a power rail (`is_power_net_name` / explicit `--power-rails`, excluding pin-guarded signals).
   - Maps each copper layer `L` to the **nearest other copper layer that carries ground/power zone fill**, ranked by `(dielectric_thickness_between, |layer_index_delta|, is_below)` (falling back to the adjacent copper layer if no layer has reference fill; `F.Cu <-> B.Cu` on 2-layer boards).
2. **Trace Sampling & Void/Split Detection (`analyze_return_path_continuity` & `_plane_net_changes` in `pcb/routing.py`, lines 430–654):**
   - Checks all non-power, non-ground track segments (`length >= 0.1 mm`) by sampling `n = max(2, int(length / 2.0) + 1)` evenly spaced points (`SAMPLE_INTERVAL = 2.0 mm`) along each segment.
   - **Void check (`reference_plane_coverage_pct`):**
     - At each sample `(px, py)` on the mapped reference layer `opp_layer`, checks whether any `ref_idxs` filled polygon lies within `radius_mm = 0.5 mm` (`fills_only=True` — pads and tracks do not count as a reference plane).
     - **Via antipad exemption:** If a sample misses zone copper, it is still credited as a hit if it falls within `via_radius + max(0.2 mm, max_zone_clearance)` of any via whose physical layer span covers `opp_layer`.
     - Reports any net with `coverage_pct < 95%`.
   - **Plane-net split crossing (`reference_changes`):**
     - Records the unique reference-plane net directly at `(px, py)` (when covered and not via-antipad-credited).
     - Groups contiguous runs of the same reference-plane net across connected segment endpoints (snapped to `0.001 mm`) and discards runs shorter than `min_run_mm = 2.0 mm` (so pad-sized islands do not trigger false splits).
     - Emits a crossing whenever consecutive retained samples on a segment (or meeting segment endpoints) switch from `net_a` to `net_b`.
3. **EMC Severity & Exceptions (`check_return_path_coverage` & `_split_crossing_findings` in `emc_rules.py`, lines 377–518; `pcb-emc-rules.md`, `GP-001`):**
   - **Void (`GP-001`) severities:**
     - `error`: `coverage < 80%` (any signal net), OR `coverage < 95%` on a high-speed/clock net (`clk`, `xtal`, `osc`, `usb`, `hdmi`, `eth`, `rgmii`, `pcie`, `ddr`, `lvds`, `mipi`, `sata`, etc.).
     - `warning`: `80% <= coverage < 95%` on non-high-speed signal nets.
     - `info`: capacitive-touch nets (`CP-003`), or missing `--full`/filled-zone data.
   - **Split crossing (`GP-001`) severities:**
     - Only evaluated for high-speed/clock nets (non-touch).
     - **Bridge-capacitor exemption:** Suppressed if any fitted (non-DNP) 2-net capacitor whose two nets equal `{net_a, net_b}` sits within `SPLIT_BRIDGE_CAP_MM = 5.0 mm` of the crossing point or either bounding sample point.
     - Emits `error` (`HIGH` normalized to `error`, `confidence: "heuristic"`).

### 4.2 Mapping onto `pcb-core`'s `LayerRole`, `FilledZone`, and Stackup

| Concept in `/kicad` + `/emc` | Current `pcb-core` / `pcb-drc` Representation | Gap / Mapping Notes |
|---|---|---|
| **Ordered copper stackup** | `Board::layers: Vec<Layer>` is already ordered top-to-bottom (`F.Cu`, `In1.Cu..`, `B.Cu`) in [`pcb_io::kicad::elements::parse_copper_layers`](../../crates/pcb-io/src/kicad/elements.rs#L351-L398). | `Layer` has `{id, name, role: LayerRole}` but **no dielectric thicknesses** between layers. On 4+ layer boards, choosing the reference layer by index adjacency (`idx ± 1`) works for standard symmetric stackups (`SIG/GND/PWR/SIG`), while exact closest-dielectric tie-breaking requires storing optional per-gap dielectric thickness (from `.kicad_pcb` `(setup (stackup ...))`). |
| **Reference plane layers** | `LayerRole::Power` / `LayerRole::Mixed` (advisory, from KiCad `(layers ...)`) + `RoutingSolution::zones: Vec<FilledZone>` where `zone.kind == FilledZoneKind::Pour`. | As `pcb-emc-rules.md` (`SU-001`) notes, KiCad types newly added inner layers `signal` by default even when poured with GND. Therefore, reference layers should be identified from **actual `FilledZoneKind::Pour` coverage on ground/power nets** (with `LayerRole::Power` as a tie-breaker/hint), not `LayerRole::Power` alone. |
| **Filled copper zones & splits/slots** | `FilledZone::polygons: Vec<FilledPolygon>` is already **hole-aware** (`outer` + `holes`) and indexed in `pcb-drc` via `IndexedFilledPolygon` ([`crates/pcb-drc/src/lib.rs`](../../crates/pcb-drc/src/lib.rs#L345-L380)). | `pcb-drc` already has exact point-in-polygon (`contains_point`) and bounded distance queries (`point_to_indexed_filled_polygon_closest_within_nm`). Sampling tracks against `indexed_zones` on the mapped reference layer with `radius` + via-antipad credit maps directly onto existing `pcb-drc` primitives without new geometry crates. |
| **Ground/power vs. signal & HS/clock net classification** | `pcb_core::Net` has only `{id, name, trace_width, min_trace_width, clearance}`. | No structured net class / signal-role flag exists yet. Reference-plane nets can be inferred from poured nets (`board.zones` / `solution.zones` with `FilledZoneKind::Pour`) plus net-name heuristics (`GND`/`VSS`/`PWR`), while high-speed/clock severity escalation can either use net-name heuristics or an optional net attribute. |
| **Bridge-capacitor exemption** | `pcb-core::Board` stores flat `pads: Vec<Pad>`, not components/values/DNP. | Without component type/DNP metadata, `pcb-drc` cannot apply the 5 mm bridge-capacitor exemption; emitting split-crossing diagnostics as `Severity::Warning` (advisory) avoids false hard failures on intentionally bridged splits. |
