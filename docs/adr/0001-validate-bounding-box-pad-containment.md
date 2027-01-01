# Keep bounding-box pad containment in `Board::validate()`

`Board::validate()` enforces that every pad center lies inside the axis-aligned `Board.outline` bounding rectangle, rather than enforcing strict substrate containment via `Board::contains_point()` (which also checks `outline_polygon` and `cutouts`). This preserves the coordinate-frame invariant that routers need (keeping grid snapping in bounds) without hard-rejecting valid real-world KiCad boards that contain castellated edge pads, overhanging mechanical shield tabs, or NPTH mounting holes centered inside `Edge.Cuts` cutouts.

## Considered Options

- **Strict substrate containment (`Board::contains_point`) for all pads:** Catches programmatic boards that place pads in cutouts or outside non-rectangular outlines, but conflicts with `pcb-io`'s bounding-box expansion and would hard-reject future real-world KiCad boards with edge-mounted or cutout-centered footprints.
- **Hybrid (`Board::contains_point` only for electrical pads with `net: Some`):** Tolerates unconnected mechanical/NPTH pads in cutouts, but still hard-rejects electrical castellated or edge-finger pads whose centers sit on or within 1 nm of a tessellated `Edge.Cuts` arc.
- **Bounding-box containment in `Board::validate()` + KiCad load warning (chosen):** Keeps `Board::validate()` focused on structural invariants that routers rely on, while `pcb-io` surfaces out-of-substrate pads as a summary warning in `LoadedKicadBoard.warnings` and `pcb-drc` continues to enforce `BoardEdge` clearance on all routed copper against `outline_polygon` and `cutouts`.

## Consequences

- `Board::validate()` ([`crates/pcb-core/src/board/validate.rs`](../../crates/pcb-core/src/board/validate.rs)) explicitly verifies that `Board.outline` encloses `outline_polygon.bbox()`, ensuring `Board::contains_point()` and `Board::validate()` never silently disagree on bounding-box prefilters even when `pcb-io` ([`crates/pcb-io/src/kicad.rs`](../../crates/pcb-io/src/kicad.rs), `LoadedKicadBoard.warnings`) expands `outline` for an overhanging pad, while `pcb-drc` ([`crates/pcb-drc/src/checks.rs`](../../crates/pcb-drc/src/checks.rs), [`crates/pcb-drc/src/zones.rs`](../../crates/pcb-drc/src/zones.rs)) enforces `BoardEdge` clearance against `outline_polygon` and `cutouts`.
- Callers that want strict substrate containment for synthetic boards should check `board.contains_point(pad.position)` directly rather than expecting `Board::validate()` to reject out-of-substrate pads.
