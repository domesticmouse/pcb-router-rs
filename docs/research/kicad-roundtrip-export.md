# Research: KiCad 6–10 Round-Trip `.kicad_pcb` / `.ses` Structure and `kicad-cli 10.0.1` DRC/Export Behavior

**Ticket:** [#312](https://github.com/domesticmouse/pcb-router-rs/issues/312) (`wayfinder:research`)
**Map:** [#311](https://github.com/domesticmouse/pcb-router-rs/issues/311) (KiCad 6–10 Fidelity, Round-Trip Export & DRC/DFM/EMC Parity)
**Blocking:** [#315](https://github.com/domesticmouse/pcb-router-rs/issues/315) (Decide KiCad round-trip export architecture and `kicad-cli` verification harness)
**Date:** 2026-12-30
**Primary sources audited:**
- Local `kicad-cli` binary (`/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli`, version `10.0.1`) — empirically tested with `pcb drc`, `pcb upgrade`, and `pcb export gerbers`
- All 10 KiCad fixtures in [`fixtures/kicad/`](../../fixtures/kicad/) (9 KiCad 10 `version 20260206` boards + KiCad 8 `version 20240108` `sample_breakout.kicad_pcb`)
- [`crates/pcb-io/src/lib.rs`](../../crates/pcb-io/src/lib.rs), [`crates/pcb-io/src/sexpr.rs`](../../crates/pcb-io/src/sexpr.rs), [`crates/pcb-io/src/kicad.rs`](../../crates/pcb-io/src/kicad.rs), [`crates/pcb-io/src/kicad/elements.rs`](../../crates/pcb-io/src/kicad/elements.rs), [`crates/pcb-io/src/kicad/geometry.rs`](../../crates/pcb-io/src/kicad/geometry.rs)
- [`crates/pcb-core/src/units.rs`](../../crates/pcb-core/src/units.rs) (`Nm::from_mm`, `Nm::as_mm`)
- Official KiCad Board File Format documentation (`dev-docs.kicad.org`) and `/kicad` / `/emc` analyzer scripts (`analyze_pcb.py`, `pcb/pipeline.py`, `envelopes/pcb.py`, `analyze_emc.py`)

---

## Executive Summary

1. **Surgical S-expression patching of the source `.kicad_pcb` is strictly superior to Specctra `.ses` export** for lossless round-trip export. Patching preserves all non-routing metadata (`version`, `layers`, `setup`/`pcbplotparams`, `footprint`s, `gr_*`, `title_block`, `embedded_fonts`, keepouts, teardrop attributes, and footprint/pad UUIDs needed for `--schematic-parity` and `/kicad`/`/emc`), supports native `(arc ...)` and `(filled_polygon ...)` write-back, and works identically for both KiCad 6–9 (integer net IDs) and KiCad 10 (name-based nets). Specctra `.ses` cannot carry filled copper zones, native arcs, teardrops, or KiCad custom rules.
2. **KiCad 10 (`version 20260206`) eliminates top-level `(net <id> "<name>")` declarations and uses name-based `(net "<name>")` on every copper primitive**, including `(segment ...)`, `(arc ...)`, `(via ...)`, `(pad ...)`, and `(zone ...)` (dropping `(net_name ...)` and omitting `(net ...)` on keepouts). KiCad 10 also renumbered non-`F.Cu` layers (e.g., `B.Cu` moved from `31` to `2`, `Edge.Cuts` from `44` to `25`), reinforcing why the exporter **must preserve the source `(layers ...)` verbatim** and emit net references matching the source file's net encoding (`version >= 20260206` or absence of top-level `(net <id> "<name>")` → name-based `(net "<name>")`; otherwise KiCad 6–9 integer `(net <id>)`).
3. **Coordinate inversion hazard in `crates/pcb-io/src/kicad.rs`:** `KicadMetadata::original_origin_mm` (`kicad.rs:588`) is captured **before** out-of-outline pad expansion (`kicad.rs:591–596`) and degenerate `< 0.1 mm` clamping (`kicad.rs:597–602`), whereas `map_pt` (`kicad.rs:604–606`) uses the **post-expansion `(min_x, max_y)`**. Inverting via `original_origin_mm` + `board.outline.height()` drifts whenever any pad lies outside `Edge.Cuts` and adds a second `0.5 nm` quantization step. Storing the exact post-expansion `(min_x, max_y)` in `f64` mm guarantees `<= 0.5 nm` (exact `0 nm` on integer-nm inputs) round-trip write-back via `kx = min_x + px.as_mm()`, `ky = max_y - py.as_mm()`.
4. **Empirical `kicad-cli 10.0.1` verification semantics:**
   - `kicad-cli pcb drc --format json --exit-code-violations` exits `0` when clean, `5` when any violation or unconnected item exists, and `3` on load failure (e.g., missing/corrupt file). Without `--exit-code-violations`, it exits `0` even when violations exist.
   - `--schematic-parity` does **not** fail the exit code when no `.kicad_sch` is present (it prints `"Failed to fetch schematic netlist for parity tests."` and emits `"schematic_parity": []` with exit `0`).
   - **Critical zone-fill finding:** `kicad-cli pcb drc` does **not** refill copper zones automatically. Stripping `(filled_polygon ...)` from `drum_sequencer_riser.kicad_pcb` caused `15 violations` + `20 unconnected items` (exit `5`); adding `--refill-zones` (and optionally `--save-board`) restored `0 violations` + `0 unconnected items` (exit `0`) and regenerated 31 `(filled_polygon ...)` blocks.

---

## 1. `.kicad_pcb` S-Expression Syntax Across KiCad 6–10

### 1.1 Format Version Timeline & Key Transitions

| KiCad Release | Typical `(version ...)` | Top-Level Net Table | Routing Element Net Ref | Unique ID Token | Notable Changes |
|---|---:|---|---|---|---|
| **KiCad 6** | `20211014` | `(net 0 "")` … `(net N "<name>")` | `(net <u32>)` (zones also `(net_name "<name>")`) | `(tstamp <uuid>)` (unquoted RFC-4122 UUID) | Replaced KiCad 5 8-hex-char timestamps with UUIDs; `(module ...)` → `(footprint ...)` |
| **KiCad 7** | `20221018` | `(net 0 "")` … `(net N "<name>")` | `(net <u32>)` | `(tstamp <uuid>)` | Added `(stroke ...)` on graphics, teardrop zones (`(attr (teardrop ...))`) |
| **KiCad 8** | `20240108` | `(net 0 "")` … `(net N "<name>")` | `(net <u32>)` | `(uuid "<uuid>")` (quoted) | Renamed `(tstamp ...)` → `(uuid "...")`; `(fp_text ...)` → `(property ...)` |
| **KiCad 9** | `20241229` | `(net 0 "")` … `(net N "<name>")` | `(net <u32>)` | `(uuid "<uuid>")` | Added `(embedded_fonts ...)`, expanded copper layers, via tenting/plugging/capping |
| **KiCad 10** | `20260206` | **Removed** (0 top-level `(net ...)` nodes) | `(net "<name>")` (quoted string) | `(uuid "<uuid>")` | Eliminated integer net indices; dropped `(net_name ...)` on zones; renumbered layer IDs (`B.Cu` = `2`, `Edge.Cuts` = `25`) |

Empirical verification from `fixtures/kicad/` and `kicad-cli pcb upgrade` (`10.0.1`) on `sample_breakout.kicad_pcb` (`version 20240108` → `version 20260206`):
- All 9 real-world fixtures (`combined_unit`, `drum_sequencer`, `drum_sequencer_riser`, `envelope_follower`, `fm_drum`, `hi_hat`, `kick_drum`, `output_mixer_2`, `snare_drum`) have `(version 20260206)`, `(generator "pcbnew")`, `(generator_version "10.0")`, **`0` top-level `(net ...)` nodes**, **`0` `(tstamp ...)` nodes**, and `410–27,270` `(uuid "...")` nodes.
- Running `kicad-cli pcb upgrade` on `sample_breakout.kicad_pcb` (KiCad 8) deleted all 4 top-level `(net ...)` declarations, converted every pad/segment/via/zone net reference to `(net "<name>")`, removed `(net_name "GND")` from the pour zone, removed `(net 0)` from the keepout zone, renumbered `B.Cu` (`31` → `2`) and `Edge.Cuts` (`44` → `25`), and synthesized `(uuid "...")` for every object.

### 1.2 Exact Routing Element S-Expressions

#### `(segment ...)`
- **KiCad 6–7:**
  ```lisp
  (segment (start 103 105) (end 107 105) (width 0.25) (layer "F.Cu") (net 1) (tstamp 01637dd6-1dc9-45a4-9801-9f2ae4c03c56))
  ```
- **KiCad 8–9:**
  ```lisp
  (segment (start 103 105) (end 107 105) (width 0.25) (layer "F.Cu") (net 1) (uuid "01637dd6-1dc9-45a4-9801-9f2ae4c03c56"))
  ```
- **KiCad 10 (`fixtures/kicad/drum_sequencer_riser.kicad_pcb`, empirically verified):**
  ```lisp
  (segment
  	(start 126.957106 66.207106)
  	(end 126.75 66)
  	(width 0.5)
  	(layer "F.Cu")
  	(net "+12V")
  	(uuid "01637dd6-1dc9-45a4-9801-9f2ae4c03c56")
  )
  ```
- Optional child: `(locked)` (or `(locked yes)` in KiCad 8+).

#### `(arc ...)`
- **KiCad 6–9:** `(arc (start X Y) (mid X Y) (end X Y) (width W) (layer "F.Cu") (net <id>) (tstamp|uuid ...))`
- **KiCad 10 (`fixtures/kicad/drum_sequencer_riser.kicad_pcb`, empirically verified):**
  ```lisp
  (arc
  	(start 126.957106 66.207106)
  	(mid 127.173879 66.53153)
  	(end 127.25 66.914213)
  	(width 0.5)
  	(layer "F.Cu")
  	(net "+12V")
  	(uuid "0ca3fc96-0950-4413-96b4-592600095c9f")
  )
  ```

#### `(via ...)`
- **KiCad 6–9:**
  ```lisp
  (via (at 106 108) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net 2) (uuid "..."))
  ```
  Optional type token right after `via`: `blind` or `micro` (e.g., `(via blind (at ...) ...)`), optional `(free)`, `(locked)`, `(remove_unused_layers ...)`, `(keep_end_layers ...)`.
- **KiCad 10 (`fixtures/kicad/drum_sequencer_riser.kicad_pcb` and `kicad-cli pcb upgrade`):**
  ```lisp
  (via
  	(at 131.5 60.75)
  	(size 0.6)
  	(drill 0.3)
  	(layers "F.Cu" "B.Cu")
  	(net "+12V")
  	(uuid "7690c033-20bc-4777-be85-6fa6f2d28120")
  )
  ```
  KiCad 10 may also emit optional `(teardrops ...)` and via-tenting blocks `(capping no)`, `(covering (front no) (back no))`, `(plugging (front no) (back no))`, `(filling no)`. Omitting them is valid; KiCad applies board defaults from `(setup ...)`.

#### `(zone ... (filled_polygon ...))`
- **KiCad 6–9 copper pour (`fixtures/kicad/sample_breakout.kicad_pcb:61–69`):**
  ```lisp
  (zone
  	(net 3)
  	(net_name "GND")
  	(layer "B.Cu")
  	(uuid "...")
  	(connect_pads (clearance 0.2))
  	(polygon (pts (xy 101 109) (xy 122 109) (xy 122 115) (xy 101 115)))
  	(filled_polygon
  		(layer "B.Cu")
  		(pts (xy 101 109.5) (xy 122 109.5) (xy 122 115) (xy 101 115))
  	)
  )
  ```
- **KiCad 10 copper pour (`fixtures/kicad/drum_sequencer_riser.kicad_pcb`):**
  - Uses `(net "GND")` with **no `(net_name ...)`**.
  - Multi-layer zones use `(layers "F.Cu" "B.Cu")` or `(layers "*.Cu")` instead of `(layer "...")`.
  - Contains `(fill yes (thermal_gap ...) (thermal_bridge_width ...) (island_removal_mode 0))` (note: `yes` flag indicates the zone has stored fills).
  - Contains zero or more `(filled_polygon (layer "<layer>") (pts (xy X Y) ...))` children.
- **KiCad 10 teardrop zone (`fixtures/kicad/drum_sequencer.kicad_pcb`):**
  - Identified by `(attr (teardrop (type padvia)))`, high priority (e.g., `(priority 30362)`), `(connect_pads yes (clearance 0))`, `(min_thickness 0.0254)`, `(fill yes (island_removal_mode 1))`, and **no `(uuid ...)`** (KiCad regenerates teardrops on demand).
  - **Patching implication:** When replacing routing in a board that had teardrop zones from a prior routing pass, **stale `(zone ... (attr (teardrop ...)))` blocks must be stripped** alongside old `(segment ...)`, `(arc ...)`, and `(via ...)` blocks, because teardrops belong to the old track/via geometry and would become dangling copper shorts or stubs!
- **Keepout zone:** Identified by `(keepout (tracks ...) (vias ...) (pads ...) (copperpour ...) (footprints ...))`. In KiCad 6–9 it carries `(net 0)`; in KiCad 10 `(net ...)` is omitted. **Must be preserved verbatim** during surgical patching.

### 1.3 UUID & `tstamp` Requirements (Empirically Verified)
- In KiCad 10.0.1, omitting `(uuid ...)` on a `(segment ...)` or duplicating a `(uuid ...)` across two segments did **not** cause `kicad-cli pcb drc` to fail (both exited `0` with 0 violations), because KiCad generates fresh in-memory `KIID`s for missing UUIDs on load.
- **However, emitting valid, unique, deterministic UUIDs (e.g., UUIDv5 derived from element kind + net + layer + quantized nm coordinates) is strongly recommended** for three reasons:
  1. `kicad-cli pcb drc --format json` reports each violating item's `"uuid"` — deterministic UUIDs keep DRC reports and git diffs stable across runs.
  2. KiCad GUI cross-probing, DRC exclusion lists (`.kicad_pro`), and incremental selection rely on unique per-item UUIDs.
  3. Token choice should match the source file's format era: `(tstamp <uuid>)` when `format_version < 20240108` (KiCad 6–7), and `(uuid "<uuid>")` when `format_version >= 20240108` (KiCad 8–10).

---

## 2. Exact Coordinate Inversion in `crates/pcb-io/src/kicad.rs`

### 2.1 Current Forward Transform and the Out-of-Outline Expansion Hazard

In [`crates/pcb-io/src/kicad.rs:580–611`](../../crates/pcb-io/src/kicad.rs#L580-L611):

```rust
let (mut min_x, mut min_y, mut max_x, mut max_y) = compute_edge_bounds_mm(&all_edge_loops)
    .unwrap_or_else(|| {
        warnings.push(...);
        compute_fallback_bounds_mm(&raw_pads, &raw_tracks, &raw_vias)
    });

let original_origin_mm = (min_x, min_y); // <-- CAPTURED BEFORE PAD EXPANSION!

// Ensure every pad center lies inside the board bounding Rect so `Board::validate()` passes.
for rp in &raw_pads {
    min_x = min_x.min(rp.pos.0);
    max_x = max_x.max(rp.pos.0);
    min_y = min_y.min(rp.pos.1);
    max_y = max_y.max(rp.pos.1);
}
if (max_x - min_x) < 0.1 {
    max_x = min_x + 10.0;
}
if (max_y - min_y) < 0.1 {
    max_y = min_y + 10.0;
}

let map_pt = |(kx, ky): (f64, f64)| -> Point {
    Point::new(Nm::from_mm(kx - min_x), Nm::from_mm(max_y - ky))
};
```

**Why naive inversion using `original_origin_mm` + `board.outline` fails:**
1. **Out-of-outline pad shift in X:** If any pad center has `rp.pos.0 < edge_min_x`, then `post_min_x < original_origin_mm.0`. Reconstructing `kx = original_origin_mm.0 + px.as_mm()` shifts every exported track, via, and zone right by `edge_min_x - post_min_x`.
2. **Out-of-outline pad shift in Y:** If any pad center has `rp.pos.1 < edge_min_y` (above the top edge in KiCad `+Y`-down space), then `post_min_y < original_origin_mm.1` while `post_max_y == edge_max_y`. Reconstructing `max_y ≈ original_origin_mm.1 + board.outline.height().as_mm()` yields `edge_min_y + (edge_max_y - post_min_y) = edge_max_y + (edge_min_y - post_min_y) ≠ post_max_y`, shifting every exported primitive down in KiCad Y!
3. **Degenerate `< 0.1 mm` guard:** If `edge_max_y - edge_min_y < 0.1`, `post_max_y` is clamped to `post_min_y + 10.0`.
4. **Double quantization:** Even with zero out-of-outline pads, `board.outline.max.y = Nm::from_mm(max_y - min_y)` rounds `max_y - min_y` to `1 nm` (`crates/pcb-core/src/units.rs:47–49`), adding up to `±0.5 nm` of avoidable drift when reconstructing `max_y` from `min_y + outline.height()`.

### 2.2 Zero-Drift Transform Contract

To guarantee zero-drift round-trip write-back, `KicadMetadata` (or a `KicadCoordTransform` field on `KicadMetadata`) must record the **exact post-expansion `(min_x, max_y)` in `f64` mm** used by `map_pt`:

- **Forward (`kicad_mm → pcb_core::Point`, `+Y` down → `+Y` up):**
  $$p_x = \operatorname{Nm::from\_mm}(k_x - \text{min\_x}), \qquad p_y = \operatorname{Nm::from\_mm}(\text{max\_y} - k_y)$$
- **Inverse (`pcb_core::Point → kicad_mm`, `+Y` up → `+Y` down):**
  $$k_x = \text{min\_x} + \frac{p_x.\text{as\_nm}()}{10^6}, \qquad k_y = \text{max\_y} - \frac{p_y.\text{as\_nm}()}{10^6}$$
- **Precision analysis:**
  - KiCad's internal unit (`pcbnew` `IU_PER_MM`) is `1,000,000 IU/mm = 1 nm`, identical to `pcb_core::Nm`.
  - KiCad serializes `.kicad_pcb` coordinates in mm to 6 decimal places (`0.000001 mm = 1 nm`, stripping trailing zeros, e.g., `126.957106`, `66.5`, `66`).
  - With `Nm::from_mm` rounding to nearest `1 nm` (`crates/pcb-core/src/units.rs:48`), any KiCad coordinate represented to `1 nm` (`1e-6 mm`) round-trips with **0 nm error** (at most `0.5 nm` for arbitrary sub-nm floats), preserving exact pad-center coincidence so `kicad-cli pcb drc` sees zero `unconnected_items` or `track_not_centered_on_via` drift.

---

## 3. Surgical S-Expression Patching vs. Specctra `.ses` Export

### 3.1 Trade-Off Comparison

| Capability | Surgical `.kicad_pcb` S-Expression Patching | Specctra `.ses` Export |
|---|---|---|
| **Direct `kicad-cli pcb drc` / `export gerbers` / `/kicad` input** | **Yes** — outputs a standalone, valid `.kicad_pcb` immediately | **No** — requires KiCad GUI (`File → Import → Specctra Session...`) or `pcbnew` Python bridge; `kicad-cli pcb import` does not support `.ses` |
| **Native `(arc ...)` preservation** | **Yes** | **No** — Specctra flattens arcs to straight segments |
| **Copper zone `(filled_polygon ...)` write-back** | **Yes** (or strip + `kicad-cli pcb drc --refill-zones --save-board`) | **No** — `.ses` carries tracks and vias only |
| **Preserves KiCad 6–10 non-routing metadata** | **Yes** (byte-for-byte outside patched routing nodes) | Depends on KiCad's `.ses` importer |
| **Teardrop / keepout / custom DRC rule fidelity** | **Yes** (keepouts untouched; stale teardrop zones cleanly removed) | Drops teardrops and `.kicad_dru` / complex keepout rules |
| **Implementation complexity in `pcb-io`** | Low — `crates/pcb-io/src/sexpr.rs` already has `skip_sexpr` for zero-copy span scanning | Medium — requires full Specctra DSN/SES serializer + unit/padstack mapping + manual KiCad re-import |

**Recommendation:** Make **surgical S-expression patching of the source `.kicad_pcb`** the primary round-trip export mechanism (optionally keeping `.ses` out of scope or secondary). Using `skip_sexpr` (`crates/pcb-io/src/sexpr.rs:365`) to record byte spans of top-level children of `(kicad_pcb ...)`, we can copy every non-routing top-level S-expression **byte-for-byte verbatim** and only replace:
1. Top-level `(segment ...)`, `(arc ...)`, `(via ...)` nodes;
2. Stale teardrop `(zone ... (attr (teardrop ...)))` nodes;
3. Inside non-keepout, non-teardrop copper pour `(zone ...)` nodes: replace existing `(filled_polygon ...)` child spans (and update `(fill ...)` to `(fill yes ...)` if writing fills, or strip `(filled_polygon ...)` if delegating refill to `kicad-cli pcb drc --refill-zones --save-board`).

### 3.2 Non-Routing Sections That Must Be Preserved Intact

Audited against all 10 `fixtures/kicad/*.kicad_pcb` files, `kicad-cli 10.0.1` (`drc --schematic-parity`, `export gerbers`), and `/kicad` (`analyze_pcb.py` / `pcb/pipeline.py` / `analyze_emc.py`):

| Section / Tag | Required By | Why Preservation Matters |
|---|---|---|
| `(version ...)`, `(generator ...)`, `(generator_version ...)` | KiCad GUI, `kicad-cli`, `analyze_pcb.py` | Determines net encoding (KiCad 6–9 integer vs. KiCad 10 name-based), layer ID numbering, and parser era (`MAX_TESTED_FORMAT_VERSION = 20260206` in `pcb/pipeline.py:72`). |
| `(general ...)` (e.g., `(thickness 1.6)`, `(legacy_teardrops no)`) | `kicad-cli`, `analyze_pcb.py`, `analyze_emc.py` | Board stackup thickness drives `analyze_pcb.py`'s `_infer_stackup` (`pcb/pipeline.py:106–134`) and EMC stackup/return-path rules (`SU-001`–`SU-003`, `GP-001`). |
| `(paper ...)`, `(title_block ...)` | KiCad GUI, PDF/Gerber title plots, `analyze_pcb.py` | Drawing sheet metadata and revision tracking. |
| `(layers ...)` | **All consumers** | Layer IDs changed between KiCad 8 (`B.Cu=31`, `Edge.Cuts=44`) and KiCad 10 (`B.Cu=2`, `Edge.Cuts=25`). Preserving verbatim guarantees valid layer IDs and canonical names. |
| `(setup ...)` (including `(stackup ...)`, `(pcbplotparams ...)`, mask clearances, via tenting/plugging) | `kicad-cli pcb export gerbers --board-plot-params`, `analyze_pcb.py`, `analyze_emc.py` | `export gerbers --board-plot-params` reads `(pcbplotparams ...)` directly; `analyze_pcb.py` reads `(stackup ...)` and `(pad_to_mask_clearance ...)` for DFM/EMC. |
| `(net <id> "<name>")` (KiCad 6–9 only) | KiCad 6–9 GUI & `kicad-cli` | Required whenever the source file uses integer net IDs; exporter must look up `<id>` from this table when emitting `(net <id>)`. |
| `(footprint ...)` (including `(uuid ...)`, `(path "/...")`, `(sheetname ...)`, `(sheetfile ...)`, `(property ...)`, `(pad ... (uuid ...))`, `(fp_*)`, footprint-level keepout `(zone ...)`, `(model ...)`) | **All consumers** — critically `kicad-cli pcb drc --schematic-parity` and `analyze_pcb.py` / `analyze_emc.py` | `--schematic-parity` matches footprints to `.kicad_sch` symbols by `(path ...)` / `(uuid ...)` and `(property "Reference" ...)` / `"Value"` / pad nets. `analyze_pcb.py` extracts silkscreen, courtyards, DNP flags, thermal pads, fiducials, test points, and footprint keepouts from `(footprint ...)`. |
| Board graphics `(gr_line ...)`, `(gr_arc ...)`, `(gr_rect ...)`, `(gr_circle ...)`, `(gr_poly ...)`, `(gr_text ...)`, `(dimension ...)`, `(target ...)`, `(table ...)` | KiCad GUI, `kicad-cli`, `export gerbers`, `analyze_pcb.py` | `Edge.Cuts` defines board outline and cutouts; `F.SilkS`/`B.SilkS`/`F.Fab`/`B.Fab` carry silkscreen and fab annotations checked by DRC (`silk_over_copper`) and `analyze_pcb.py`. |
| Keepout `(zone ... (keepout ...))` & `(group ...)` | KiCad GUI, `kicad-cli`, `analyze_pcb.py` | Rule areas and component/routing groups (`extract_groups` in `pcb/pipeline.py:32`). |
| Copper pour `(zone ...)` header & `(polygon ...)` | KiCad GUI, `kicad-cli`, `analyze_pcb.py`, `analyze_emc.py` | Preserves zone outline, priority, net, clearance, thermal relief settings, island removal, and UUID; only `(filled_polygon ...)` children need updating or stripping for refill. |
| `(embedded_fonts ...)`, `(embedded_files ...)` | KiCad 9–10 GUI & `kicad-cli` | Custom fonts and embedded assets. |

---

## 4. Empirical `kicad-cli 10.0.1` Verification Semantics

All commands below were executed empirically against `kicad-cli 10.0.1` (`/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli`) on `fixtures/kicad/drum_sequencer_riser.kicad_pcb` (KiCad 10) and `fixtures/kicad/sample_breakout.kicad_pcb` (KiCad 8), with outputs written to `/tmp/kicad_research_out/`.

### 4.1 `kicad-cli pcb drc` Flags & Exit Codes

**Exact signature (`kicad-cli pcb drc --help`):**
```text
kicad-cli pcb drc
  [--output OUTPUT_FILE]
  [--format json|report]              # default: "report"
  [--units in|mm|mils]                # default: "mm"
  [--all-track-errors]                # report all errors per track (not just first)
  [--schematic-parity]                # check PCB vs sibling .kicad_sch
  [--severity-all | --severity-error | --severity-warning | --severity-exclusions]
  [--exit-code-violations]            # return nonzero exit code on violations/unconnected
  [--refill-zones]                    # refill copper zones in memory before DRC
  [--save-board]                      # persist refilled board (requires --refill-zones)
  [--define-var KEY=VALUE]...
  INPUT_FILE
```

**Empirically verified exit codes:**

| Scenario | Command Flags | Exit Code | Stdout/Stderr Observation |
|---|---|---:|---|
| Clean KiCad 10 board (`drum_sequencer_riser`) | `--format json` | `0` | `Found 0 violations`, `Found 0 unconnected items` |
| Clean KiCad 10 board (`drum_sequencer_riser`) | `--format json --exit-code-violations` | `0` | `Found 0 violations`, `Found 0 unconnected items` |
| Clean board, **no `.kicad_sch`**, with `--schematic-parity` | `--schematic-parity --format json --exit-code-violations` | `0` | Prints `"Failed to fetch schematic netlist for parity tests. Schematic parity tests require a fully annotated schematic."`, writes `"schematic_parity": []` |
| Board with DRC violations (`sample_breakout`: 1 error + 3 warnings) | `--format json` (NO `--exit-code-violations`) | `0` | `Found 4 violations`, `Found 0 unconnected items` |
| Board with DRC violations (`sample_breakout`) | `--format json --exit-code-violations` | **`5`** | `Found 4 violations`, `Found 0 unconnected items` |
| Board with 0 violations, 1 unconnected net (`T4_TRIG` removed) | `--format json --exit-code-violations` | **`5`** | `Found 0 violations`, `Found 1 unconnected items` |
| Board with stripped `(filled_polygon ...)` | `--format json --exit-code-violations` (NO `--refill-zones`) | **`5`** | `Found 15 violations`, `Found 20 unconnected items` |
| Same stripped board **with** `--refill-zones --save-board` | `--format json --refill-zones --save-board --exit-code-violations` | **`0`** | `Found 0 violations`, `Found 0 unconnected items`, `Saved board` (wrote 31 `filled_polygon` blocks) |
| Nonexistent / unloadable input file | `--format json` | **`3`** | `Failed to load board` |
| Invalid CLI argument | e.g., unknown flag | **`1`** | `Unknown argument: ...` |

**Harness implications:**
- Always pass `--format json --exit-code-violations` (and `--all-track-errors` for complete diagnostics).
- Distinguish exit code `0` (pass), `5` (DRC violations / unconnected items found — JSON report written), `3` (board load/parse error), and `1` (CLI usage error).
- Only pass `--schematic-parity` when a sibling `.kicad_sch` exists (otherwise `kicad-cli` silently skips parity with exit `0` and a stderr/stdout warning; the harness should explicitly track whether parity actually ran rather than treating `"schematic_parity": []` as a verified pass).
- On macOS in sandboxed environments, `kicad-cli` emits benign `Error: Directory '.../Library/Preferences/kicad/10.0' couldn't be created (error 17: File exists)` lines to stderr; parsers must read the `--output` JSON file rather than stdout/stderr.

### 4.2 `kicad-cli pcb drc --format json` Schema (`drc.v1.json`)

Empirically captured from `kicad-cli 10.0.1`:

```json
{
  "$schema": "https://schemas.kicad.org/drc.v1.json",
  "coordinate_units": "mm",
  "date": "2026-12-30T21:00:42",
  "kicad_version": "10.0.1",
  "source": "riser_unconn2.kicad_pcb",
  "included_severities": ["error", "warning"],
  "ignored_checks": [
    { "key": "missing_courtyard", "description": "Footprint has no courtyard defined" }
  ],
  "violations": [
    {
      "type": "starved_thermal",
      "severity": "error",
      "description": "Thermal relief connection to zone incomplete (layer B.Cu; zone min spoke count 2; actual 1)",
      "items": [
        { "description": "Zone [GND] on B.Cu, priority 0", "pos": { "x": 101.0, "y": 109.0 }, "uuid": "c05db98b-..." },
        { "description": "PTH pad 3 [GND] of U1", "pos": { "x": 120.0, "y": 110.0 }, "uuid": "58dc694f-..." }
      ]
    }
  ],
  "unconnected_items": [
    {
      "type": "unconnected_items",
      "severity": "error",
      "description": "Missing connection between items",
      "items": [
        { "description": "PTH pad 9 [T4_TRIG] of J_MX", "pos": { "x": 155.32, "y": 53.55 }, "uuid": "30780d23-..." },
        { "description": "PTH pad 2 [T4_TRIG] of SW13", "pos": { "x": 191.11, "y": 66.34 }, "uuid": "06111354-..." }
      ]
    }
  ],
  "schematic_parity": []
}
```

Key schema details:
- Three violation arrays at top level: `violations[]`, `unconnected_items[]`, and `schematic_parity[]`. All three share the same entry shape: `{ type: string, severity: "error" | "warning" | "exclusion", description: string, items: [{ description: string, pos: { x: number, y: number }, uuid: string }] }`.
- By default (`included_severities: ["error", "warning"]`), both errors and warnings trigger `--exit-code-violations` (`5`). To gate strictly on errors, either pass `--severity-error` or filter `severity == "error"` in the parsed JSON.

### 4.3 `kicad-cli pcb export gerbers` Flags & Output Behavior

**Exact signature (`kicad-cli pcb export gerbers --help`):**
```text
kicad-cli pcb export gerbers
  [--output OUTPUT_DIR]               # trailing slash / directory path
  [--layers LAYER_LIST]               # comma-separated untranslated names, e.g. F.Cu,B.Cu,Edge.Cuts
  [--common-layers COMMON_LAYER_LIST]
  [--board-plot-params]               # honor (pcbplotparams ...) stored in .kicad_pcb
  [--check-zones]                     # check and refill zones if required before plotting
  [--precision 5|6]                   # default: 6 (1 nm resolution)
  [--no-x2] [--no-netlist] [--no-protel-ext] [--subtract-soldermask]
  [--use-drill-file-origin] [--disable-aperture-macros]
  INPUT_FILE
```

**Empirically verified behavior:**
- `kicad-cli pcb export gerbers --output /tmp/.../gerbers_riser/ fixtures/kicad/drum_sequencer_riser.kicad_pcb` exited `0` and emitted 20 layer Gerbers (Protel extensions `.gtl`, `.gbl`, `.gts`, `.gbs`, `.gto`, `.gbo`, `.gm1`, etc.) plus `drum_sequencer_riser-job.gbrjob`.
- `kicad-cli pcb export gerbers --layers F.Cu,B.Cu,Edge.Cuts --board-plot-params --output /tmp/.../gerbers_sample/ fixtures/kicad/sample_breakout.kicad_pcb` exited `0` and emitted `sample_breakout-F_Cu.gbr`, `sample_breakout-B_Cu.gbr`, `sample_breakout-Edge_Cuts.gbr`, and `sample_breakout-job.gbrjob` (using `.gbr` because `usegerberextensions no` in board plot params).
- Note: Gerber export does **not** include Excellon drill files; full fab smoke checks pair `export gerbers` with `kicad-cli pcb export drill`.
