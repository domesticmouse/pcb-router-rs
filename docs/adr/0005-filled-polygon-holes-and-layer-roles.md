# Hole-Aware Filled Polygons and Advisory Layer Roles

`FilledZone` represents each copper island as a `FilledPolygon { outer: Polygon, holes: Vec<Polygon> }` instead of a flat `Vec<Polygon>`, while `Layer` carries an advisory KiCad-aligned `LayerRole { Signal, Power, Mixed, Jumper }` (default `Signal`) rather than routing-engine-specific plane/pour variants. Together these keep `pcb-core` minimal, exact, and faithful to both KiCad 6–10 files and native integer polygon boolean outputs without leaking pourer or router policy into the core board schema.

## Considered Options

- **Flat `Vec<Polygon>` with synthesized **Keyhole Seams** on `FilledZone`:** Forces the in-repo pour filler to slice every perforated copper island with synthetic zero-width opposing edges (`i_overlay` and `clipper2-rust` both emit explicit outer + hole rings), complicating pour generation, DRC boundary distance, and SVG rendering just to mimic KiCad's S-expression serialization.
- **Hole-aware `FilledPolygon { outer: Polygon, holes: Vec<Polygon> }` with legacy **Keyhole Seam** compatibility (chosen):** In-repo pours emit explicit outer (CCW) and hole (CW) rings without synthetic keyhole seams, while KiCad-imported reference polygons load into `outer` with empty `holes` and continue to use existing **Keyhole Seam** handling in `pcb-drc`. Winding is documented as a pourer convention rather than enforced in `pcb-core` validation so imported KiCad polygons of either winding remain valid.
- **Routing-policy variants on `Layer` (e.g., `DedicatedPlane`, `PowerPourOnly`, `Signal`):** Conflates board stackup metadata with router policy and cannot represent a KiCad `power` layer cleanly without inspecting its **Zone Outlines** (both an unbroken **Copper Plane** and split power-rail pours are tagged `power` in KiCad).
- **Advisory `LayerRole { Signal, Power, Mixed, Jumper }` on `Layer` (chosen):** Preserves KiCad's `(layers ...)` metadata losslessly in `pcb-io` while letting routing engines combine `LayerRole::Power` with the layer's declared **Zone Outlines** (and optional policy overrides) to distinguish a dedicated **Copper Plane** from split power pours.

## Consequences

- `pcb-drc`, `pcb-svg`, and `pcb-io` must handle both `FilledPolygon.holes` (for in-repo pours) and **Keyhole Seams** inside `FilledPolygon.outer` (for KiCad-imported reference zones); both paths coexist deliberately rather than being redundant legacy code.
- `ZoneOutline` remains self-contained on `Board` with explicit `clearance: Nm`, `priority: u32`, `pad_connection: PadConnection`, `min_thickness: Nm`, `thermal_gap: Nm`, `thermal_bridge_width: Nm`, and `island_removal: IslandRemoval` (leaving `DesignRules` unchanged), and `Pad` gains `zone_connect: Option<PadConnection>` with footprint-level overrides flattened in `pcb-io`.
- See Wayfinder decision ticket [#110](https://github.com/domesticmouse/pcb-router-rs/issues/110) and [docs/research/kicad-zone-and-layer-semantics.md](../research/kicad-zone-and-layer-semantics.md).
