# Two-Layer Poured-Net Deferral, Connectivity Stitching, and Recovery

On 2-layer boards with declared **Zone Outlines** (dual-sided `GND` pours or single-sided `B.Cu`-only pours), routers defer a poured net during initial signal routing whenever 100% of its connectable pads fall inside (or project onto) a same-net **Zone Outline**, unify disconnected pad-bearing components with a minimum-via spanning forest of **Stitching Vias**, rescue and multi-stitch large padless **Dead Copper** islands (`>= 10 mm²` default), and escalate any remaining stranded pads or components through a 3-tier recovery ladder (off-grid dog-bone fanout → pour-aware fallback trace → bounded targeted rip-up-and-reroute) before a final `pcb-pour` pass.

## Considered Options

- **Route all nets normally up front, then pour into leftover space:** Consumes routing channels on 2-layer boards for long `GND` traces, fragments the pours into small islands before stitching, and inflates `poured_net_wirelength_mm`.
- **Defer any net that has at least one Zone Outline, unconditionally:** Misclassifies nets with only a small local shield pour, forcing most of their pads into a constrained post-signal recovery pass.
- **Defer only when 100% of connectable pads lie inside or project onto a same-net Zone Outline (chosen):** Handles both dual-sided `GND` pours and single-sided `B.Cu`-only pours uniformly (excluding `PadConnection::None` pads, which are picked up in recovery), while routing partially-poured nets normally.
- **Stitch pad-bearing components only and delete all padless Dead Copper:** Wastes large, easily-grounded copper regions on 2-layer boards under KiCad's default `IslandRemoval::Always`, hurting return paths and copper balance.
- **Unify pad-bearing components with 1 via per merge + rescue/multi-stitch large Dead Copper islands `>= 10 mm²` at `5 mm` min spacing (chosen):** Minimizes via count for electrical connectivity while grounding large islands with `2+` spaced **Stitching Vias** (or 1 via if only one legal site fits) and leaving smaller/non-overlapping islands to `zone.island_removal`.
- **Abort with `RouteError::RoutingFailed` if recovery fails:** Prevents `pcb-drc` and `pcb-bench` from diagnosing or scoring near-complete boards; returning the best partial `RoutingSolution` after the bounded R&R cap (default `3` outer iterations) keeps diagnostics uniform.

## Consequences

- The stitcher consumes both `PourResult.zones` and `PourResult.dead_copper` from `pcb-pour` (ADR-0006) — allowing padless islands to serve as stepping-stone bridges or multi-stitched rescues without a separate "disable island removal" mode — and always runs a final `pcb-pour` pass so rescued islands promote into `FilledZone`s and remaining small islands are pruned.
- Legal **Stitching Via** placement subtracts foreign clearance halos, via **Keepouts**, board-edge margin, **Drill Overlap** zones, and same-net **Surface-Mount Pads (SMD)** (when `!board.rules.allow_via_in_pad`) from the opposite-layer overlap polygon, placing vias at the maximum-margin interior point sized at **Routing Target** dimensions.
- Multi-poured-net 2-layer boards process deferred nets in descending zone priority order (`(Reverse(max_priority), net_id)`) with intermediate re-pours when a higher-priority net adds vias or tracks.
- Periodic stitching grids, board-edge via fences, and return-path vias near signal transitions remain separate optional EMI policies; exact crate/trait placement (`Router::route` vs. post-route pipeline stage) is deferred to the pipeline-boundary decision.
- See Wayfinder decision ticket [#113](https://github.com/domesticmouse/pcb-router-rs/issues/113).
