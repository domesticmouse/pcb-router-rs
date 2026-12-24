# Use Directional Diagonal-Edge Occupancy in `pcb-router-grid`

`pcb-router-grid` enforces 45° track clearances and X-crossing avoidance using per-square directional diagonal occupancy grids (`occ_diag_slash` for `/` steps `(x,y)-(x+1,y+1)` and `occ_diag_bslash` for `\` steps `(x+1,y)-(x,y+1)`), a shared `history_diag: Vec<u32>` PathFinder history grid, and bit-packed static obstacle flags (`static_flags: Vec<u8>`), backed by exact precomputed segment-to-point halos. Exhaustive verification over the octilinear unit-step lattice shows that the only non-endpoint segment-to-segment distance cases are same-square diagonal X-crossings; every other octilinear pair's exact **Centerline Distance** equals a segment-to-lattice-endpoint distance, making directional diagonal occupancy 100% exact without inflating orthogonal channels or quadrupling grid resolution.

## Considered Options

- **Cell-only disk halos (`build_disk_halo`, status quo):** Misses same-square diagonal X-crossings whenever `trace_width + clearance <= pitch` and under-protects parallel 45° tracks by up to `pitch / sqrt(2)`, causing DRC clearance violations on fine-pitch or tightly packed diagonal routes.
- **Inflated disk halo (`R + pitch / sqrt(2)`) + corner-cut X-crossing check:** Zero extra grid memory, but over-inflates *orthogonal* track-to-track and track-to-via clearances by up to `~0.18 mm` at `0.25 mm` pitch (nearly a full grid pitch), hurting routability in tight channels and BGA escapes.
- **Half-pitch (2×) grid:** Resolves diagonal midpoints directly as grid nodes, but quadruples cell count (`4×` memory and search space), blowing past the `64 MiB` `combined_unit` heap budget.
- **Directional diagonal-edge occupancy + exact segment-to-point halos (chosen):** Keeps A\* transitions `O(1)` per orthogonal or diagonal move, detects X-crossings and 45° conflicts symmetrically in both `astar_search` and `has_conflict` (with PathFinder history escalation via `history_diag`), and imposes zero conservatism on orthogonal tracks.

## Consequences

- Shrinking A\* `parent: Vec<usize>` to `Vec<u32>` (safe since `total_cells <= 20_000_000 < u32::MAX`) and packing `static_track_blocked`, `static_via_blocked`, `static_diag_slash_blocked`, and `static_diag_bslash_blocked` into a single `static_flags: Vec<u8>` recovers `5 B/cell`, so adding `occ_diag_slash` (`u16`), `occ_diag_bslash` (`u16`), and `history_diag` (`u32`) brings `GridEngine` from `30 B/cell` to `33 B/cell` (`~58.9 MiB` on `combined_unit`, staying within the `64 MiB` budget test).
- `static_flags` evaluates exact diagonal `Segment` clearance against non-rectangular **Board Substrate** boundaries and `tracks`-blocking **Keepouts** (convex rectangular outlines without cutouts need no extra diagonal margin check).
- `PadObstacleGrid` retains its `7.14 MiB` (`<= 10 MiB`) footprint by keeping the orthogonal side-cell (`s1`/`s2`) guard for diagonal moves past foreign pads, leaving per-net and off-grid pad-entry redesign to [Design per-net rule fidelity and off-grid pad entry in pcb-router-grid](https://github.com/domesticmouse/pcb-router-rs/issues/70).
- See Wayfinder decision ticket [#69](https://github.com/domesticmouse/pcb-router-rs/issues/69) for full halo symmetry and deduplication details.
