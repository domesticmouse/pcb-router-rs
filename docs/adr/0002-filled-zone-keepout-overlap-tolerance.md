# Check filled-zone keepout violations by 10 nm eroded-interior overlap

`check_drc` flags a **Filled Copper Zone** keepout violation only when the copper polygon intersects the keepout's strict interior at a penetration depth greater than `10 nm`, computed against the keepout's own boundary rather than the zone's boundary. This permits KiCad's legal flush keepout cutouts (`0 nm` boundary contact) and `±1 nm` diagonal vertex quantization on circular keepouts without false positives, while remaining immune to **Keyhole Seams** inside filled-zone polygons.

## Considered Options

- **Closed boundary touch (`d == 0`) or zero-tolerance edge crossing:** Matches naive polygon intersection, but KiCad subtracts `(keepout (copperpour not_allowed))` directly from copper pours with zero extra margin (`0 nm` edge touch across all 85 shared-layer keepouts in the KiCad fixture suite) and 6-decimal mm serialization shifts circular keepout vertices by `±1 nm` (1,286 scissors-crossings up to `1.28 nm` penetration across 77 circular jack keepouts; see [kicad-filled-zones.md](../research/kicad-filled-zones.md)), producing 77–85 false positives on valid boards.
- **Measure keepout vertex penetration against the zone's boundary (`point_to_polygon_boundary_distance_nm` on the zone):** Fails on polygons with **Keyhole Seams**, because interior bridge edges appear in the zone's edge list and can report `0 nm` boundary distance for a keepout vertex located deep inside solid copper.
- **10 nm eroded-keepout interior overlap (`polygon_overlaps_keepout_nm`, chosen):** Tests whether the zone enters `{ p in K : dist(p, ∂K) > 10 nm }` (exact inset rectangle for rectangular keepouts; zone vertices, crossing chord midpoints, and inward-offset keepout samples for polygonal keepouts). Never queries boundary distance on the zone polygon, stays comfortably above `1.28 nm` KiCad quantization jitter (matching `CONTACT_EPS_NM = 10 nm`), and catches every genuine copper intrusion `> 10 nm`.

## Consequences

- Tracks and vias continue to enforce `1 nm` (`CLEARANCE_EPS_NM`) keepout entry checks, while filled copper zones use the `10 nm` (`ZONE_KEEPOUT_EPS_NM`) strict-interior overlap rule (`indexed_filled_polygon_overlaps_keepout_nm` in [`crates/pcb-core/src/distance/polygon.rs`](../../crates/pcb-core/src/distance/polygon.rs), which delegates to `indexed_polygon_overlaps_keepout_nm` when `holes` is empty and is called by `check_filled_zones` in [`crates/pcb-drc/src/zones.rs`](../../crates/pcb-drc/src/zones.rs)).
- Any keepout thinner than `20 nm` has an empty `10 nm`-eroded interior and cannot trigger a filled-zone keepout violation; all physical PCB keepouts are orders of magnitude larger.
- Callers implementing custom zone-to-keepout checks in future routers must likewise allow flush `0 nm` keepout boundaries and avoid measuring inward distance to a **Keyhole Seam** polygon's raw edge list.
