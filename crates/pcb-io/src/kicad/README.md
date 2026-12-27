# KiCad Importer Submodules (`crates/pcb-io/src/kicad`)

## Overview
Internal parsing submodules for the `pcb-io` KiCad importer. This package extracts raw board elements (nets, layers, pads, tracks, vias, keepouts, zone outlines, and filled zones), tessellates and chains `Edge.Cuts` and polygon geometry in millimeters, and resolves hierarchical design rules across `.kicad_pcb`, `.kicad_pro`, copper inference, and explicit user overrides.

## Interface
- `[elements.rs:NetRegistry]` (`new`, `register_declared`, `resolve_expr`, `into_parts`): `pub(super)` registry tracking declared/interned nets and ignored net names.
- `[elements.rs:RawPad]`, `[elements.rs:RawTrack]`, `[elements.rs:RawVia]`, `[elements.rs:RawKeepout]`, `[elements.rs:RawZoneOutline]`, `[elements.rs:ZonePourRules]`, `[elements.rs:RawFilledZone]`: `pub(super)` raw millimeter-space intermediate representations for parsed KiCad elements.
- `[elements.rs:parse_copper_layers]`, `[elements.rs:parse_zone_layers]`, `[elements.rs:parse_via_layers]`: `pub(super)` layer stackup and layer-set parsers.
- `[elements.rs:extract_footprint_ref]`, `[elements.rs:parse_raw_pad]`, `[elements.rs:parse_keepout_zone]`, `[elements.rs:is_teardrop_zone]`, `[elements.rs:parse_zone_pour_rules]`, `[elements.rs:parse_zone_connect_override]`: `pub(super)` S-expression element parsers.
- `[geometry.rs:tessellate_arc_mm]`: `pub fn` tessellating a 3-point millimeter arc `(start, mid, end)` within `tol_mm`.
- `[geometry.rs:parse_xy]`, `[geometry.rs:parse_at_opt_rot]`, `[geometry.rs:transform_fp_point]`, `[geometry.rs:collect_graphic_edge_cuts]`, `[geometry.rs:collect_graphic_edge_cuts_slice]`, `[geometry.rs:parse_pts_mm]`, `[geometry.rs:chain_open_segments_mm]`, `[geometry.rs:compute_edge_bounds_mm]`, `[geometry.rs:compute_fallback_bounds_mm]`: `pub(super)` millimeter coordinate, outline, and bounds helpers.
- `[rules.rs:resolve_design_rules]`: `pub(super)` design-rule resolver returning `(DesignRules, RuleSource)` from `.kicad_pcb`, optional `.kicad_pro` JSON, copper geometry, and `DesignRulesOverride`.

## Invariants
- `[elements.rs:NetRegistry::intern_name]` / `[elements.rs:NetRegistry::register_declared]` / `[elements.rs:NetRegistry::resolve_expr]`: `NetId` values are 1-based contiguous and deduplicated by name; empty names, ignored net names, and KiCad net number `0` are never registered and resolve to `None`; supports KiCad 6–9 (`(net <u32>)` / `(net <u32> "<name>")`) and KiCad 10 (`(net "<name>")`).
- `[elements.rs:parse_copper_layers]` / `[elements.rs:parse_via_layers]`: Copper layers are canonically ordered (`F.Cu`, inner layers by KiCad ID, `B.Cu`) with contiguous `LayerId(0..n)` (falling back to 2-layer `F.Cu`/`B.Cu` if none are declared); via layer spans are always ordered `(min, max)`.
- `[elements.rs:parse_keepout_zone]`: Omitted keepout flags default asymmetrically (`tracks=true`, `vias=true`, `copper_pours=false` per ADR-0003); returns `None` when `!restrictions.any()`.
- `[elements.rs:parse_raw_pad]`: `rotation_mdeg` is normalized to `[0, 360_000)`; `np_thru_hole` pads with `drill/size <= 0.0` return `None` and otherwise emit an unnetted `Circle` on `LayerSet::All` with `is_plated_tht = false`; `roundrect` clamps `rratio` to `[0.0, 0.5]` (default `0.25`) and caps corner radius at `min(w, h) / 2`; pad-level `zone_connect` overrides footprint-level `zone_connect`.
- `[elements.rs:parse_zone_pour_rules]` / `[elements.rs:parse_zone_connect_override]`: Enforces `clearance_mm >= 0.0`, `min_thickness_mm > 0.0`, `thermal_gap_mm >= 0.0`, `thermal_bridge_width_mm > 0.0`, and maps KiCad `zone_connect` integers (`-1 => None`, `0 => PadConnection::None`, `1 => Thermal`, `2 => Solid`, `3 => ThruHoleOnly`).
- `[geometry.rs:tessellate_arc_mm]` / `[geometry.rs:chain_open_segments_mm]` / `[geometry.rs:collect_graphic_edge_cuts_slice]`: Collinear or degenerate arcs return `[start, mid, end]`, otherwise 4..=64 segments preserving exact endpoints; only `"Edge.Cuts"` primitives are collected; consecutive points closer than `1e-5 mm` are deduplicated; `compute_fallback_bounds_mm` expands element bounds by `2.0 mm` per side or defaults to `(0.0, 0.0, 20.0, 20.0)`.
- `[rules.rs:resolve_design_rules]`: Strict rule precedence is `DesignRules::default()` -> legacy `.kicad_pcb (setup ...)` (`RuleSource::KicadPcbSetup`) -> sibling `.kicad_pro` JSON (`RuleSource::KicadPro`) -> copper inference (`RuleSource::InferredFromCopper`, only when prior source is `Default` or `KicadPcbSetup`) -> explicit `DesignRulesOverride` (`RuleSource::Override`).
- `[rules.rs:resolve_design_rules]` / `[rules.rs:apply_target_and_floor]` / `[rules.rs:apply_net_target_and_floor]` / `[rules.rs:apply_kicad_pro_rules]`: Guarantees `via_drill < via_diameter`, `effective_min_via_drill() < effective_min_via_diameter()`, board and per-net routing targets `>=` their respective DRC floors, and deterministic composite netclass resolution (KiCad 6 `classes[].nets`, KiCad 7–10 `netclass_patterns`, KiCad 8–10 `netclass_assignments`) sorted by ascending priority with class-name tie-breaker.

## Side Effects
- `[elements.rs:NetRegistry::register_declared]` / `[elements.rs:NetRegistry::resolve_expr]`: Mutates internal `NetRegistry` tables in place.
- `[elements.rs:parse_zone_pour_rules]`, `[elements.rs:parse_zone_connect_override]`, `[elements.rs:parse_copper_layers]`, `[elements.rs:parse_raw_pad]`, `[rules.rs:resolve_design_rules]`: Appends non-fatal diagnostic strings to caller-supplied `warnings: &mut Vec<String>`.
- `[geometry.rs:collect_graphic_edge_cuts]` / `[geometry.rs:collect_graphic_edge_cuts_slice]`: Appends extracted `Edge.Cuts` geometry to caller-supplied `closed_loops` and `open_segs`.
- `[rules.rs:resolve_design_rules]`: Mutates `nets: &mut [Net]` in place with resolved netclass and override trace widths, minimum trace widths, and clearances.

## Verification
- Run: `cargo test -p pcb-io`
