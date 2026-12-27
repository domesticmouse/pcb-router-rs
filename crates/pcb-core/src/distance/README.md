# `pcb-core/src/distance`

## Overview
Euclidean distance, closest-point witness, signed board-margin, and keepout-overlap geometry kernels for `pcb-core`. Implements exact and BVH-accelerated queries across points, segments, axis-aligned rectangles, rotated/shaped pads, polygons, filled polygons with holes, keepouts, and board outlines/cutouts. Re-exported to callers through `../distance.rs`.

## Interface
- `[segment.rs:segments_intersect]` `pub fn segments_intersect(a: Segment, b: Segment) -> Option<Point>` — exact `orient2d` intersection check returning the rounded `Point` witness when segments intersect.
- `[segment.rs:point_to_segment_distance_nm]` / `[segment.rs:point_to_segment_closest_nm]` — distance (`f64`) and `ClosestPoints` between a `Point` and a `Segment`.
- `[segment.rs:segment_to_segment_distance_nm]` / `[segment.rs:segment_to_segment_closest_nm]` — distance (`f64`) and `ClosestPoints` between two `Segment`s.
- `[segment.rs:point_to_rect_distance_nm]` / `[segment.rs:point_to_rect_closest_nm]` — distance (`f64`) and `ClosestPoints` between a `Point` and a `Rect`.
- `[segment.rs:segment_to_rect_distance_nm]` / `[segment.rs:segment_to_rect_closest_nm]` — distance (`f64`) and `ClosestPoints` between a `Segment` and a `Rect`.
- `[segment.rs:point_to_segment_f64]`, `[segment.rs:segment_to_segment_f64]`, `[segment.rs:segment_to_local_box_f64]` (`pub(super)`) — `f64` `Vec2` primitive kernels shared by sibling submodules.
- `[pad.rs:point_to_pad_distance_nm]` / `[pad.rs:point_to_pad_closest_nm]` — copper-edge distance (`f64`) and `ClosestPoints` between a `Point` and a `Pad`.
- `[pad.rs:segment_to_pad_distance_nm]` / `[pad.rs:segment_to_pad_closest_nm]` — centerline-to-pad-edge distance (`f64`) and `ClosestPoints` between a `Segment` and a `Pad`.
- `[pad.rs:pad_to_pad_distance_nm]` / `[pad.rs:pad_to_pad_closest_nm]` — edge-to-edge copper distance (`f64`) and `ClosestPoints` between two `Pad`s.
- `[polygon.rs:point_to_polygon_boundary_distance_nm]` / `[polygon.rs:point_to_polygon_boundary_closest_nm]` — boundary-only distance (`f64`) and `ClosestPoints` from a `Point` to a `Polygon`.
- `[polygon.rs:point_to_polygon_distance_nm]` / `[polygon.rs:point_to_polygon_closest_nm]` — filled-polygon distance (`f64`) and `ClosestPoints` from a `Point` to a `Polygon`.
- `[polygon.rs:segment_to_polygon_distance_nm]` / `[polygon.rs:segment_to_polygon_closest_nm]` — distance (`f64`) and `ClosestPoints` between a `Segment` and a `Polygon`.
- `[polygon.rs:pad_to_polygon_distance_nm]` / `[polygon.rs:pad_to_polygon_closest_nm]` — distance (`f64`) and `ClosestPoints` between a `Pad` and a `Polygon`.
- `[polygon.rs:polygon_to_polygon_distance_nm]` / `[polygon.rs:polygon_to_polygon_closest_nm]` — distance (`f64`) and `ClosestPoints` between two `Polygon`s.
- `[polygon.rs:point_to_keepout_distance_nm]` / `[polygon.rs:point_to_keepout_closest_nm]`, `[polygon.rs:segment_to_keepout_distance_nm]` / `[polygon.rs:segment_to_keepout_closest_nm]`, `[polygon.rs:polygon_to_keepout_distance_nm]` / `[polygon.rs:polygon_to_keepout_closest_nm]` — distance (`f64`) and `ClosestPoints` against a `Keepout`.
- `[polygon.rs:polygon_overlaps_keepout_nm]`, `[polygon.rs:indexed_polygon_overlaps_keepout_nm]`, `[polygon.rs:indexed_filled_polygon_overlaps_keepout_nm]` — eroded keepout interior overlap checks returning `Option<Point>` witness.
- `[polygon.rs:point_to_indexed_polygon_boundary_closest_nm]`, `[polygon.rs:point_to_indexed_polygon_closest_within_nm]`, `[polygon.rs:segment_to_indexed_polygon_closest_within_nm]`, `[polygon.rs:pad_to_indexed_polygon_closest_within_nm]`, `[polygon.rs:indexed_polygon_to_indexed_polygon_closest_within_nm]`, `[polygon.rs:indexed_polygons_within_distance_nm]` — BVH-indexed `IndexedPolygon` bounded distance and witness queries.
- `[polygon.rs:point_to_indexed_filled_polygon_closest_within_nm]`, `[polygon.rs:segment_to_indexed_filled_polygon_closest_within_nm]`, `[polygon.rs:pad_to_indexed_filled_polygon_closest_within_nm]`, `[polygon.rs:indexed_filled_polygon_to_indexed_filled_polygon_closest_within_nm]`, `[polygon.rs:indexed_filled_polygons_within_distance_nm]`, `[polygon.rs:indexed_filled_polygon_within_polygon_nm]`, `[polygon.rs:point_to_filled_polygon_distance_nm]` — hole-aware `FilledPolygon` / `IndexedFilledPolygon` queries.
- `[polygon.rs:MAX_SAFE_EXPAND_NM]`, `[polygon.rs:expand_rect_by_nm]` (`pub(super)`) — overflow-safe `Rect` expansion helper shared with `board.rs`.
- `[board.rs:point_to_outline_margin_nm]` / `[board.rs:point_to_outline_margin_closest_nm]`, `[board.rs:segment_to_outline_margin_nm]` / `[board.rs:segment_to_outline_margin_closest_nm]` — signed margin (`f64` / `SignedMargin`) against a rectangular `Rect` outline.
- `[board.rs:point_to_board_margin_nm]` / `[board.rs:point_to_board_margin_closest_nm]`, `[board.rs:segment_to_board_margin_nm]` / `[board.rs:segment_to_board_margin_closest_nm]`, `[board.rs:polygon_to_board_margin_nm]` / `[board.rs:polygon_to_board_margin_closest_nm]` — signed margin against full `Board` substrate (`outline_polygon` or `outline`, minus `cutouts`).
- `[board.rs:point_to_indexed_board_margin_closest_nm]`, `[board.rs:indexed_polygon_to_board_margin_closest_within_nm]`, `[board.rs:indexed_filled_polygon_to_board_margin_closest_within_nm]` — BVH-indexed board-margin queries for points, `IndexedPolygon`, and `IndexedFilledPolygon`.

## Invariants
- `[segment.rs:point_to_segment_f64]` Degenerate zero-length segments (`len_sq == 0.0`) return `(p.sub(a).len(), a)`; non-degenerate projections clamp `t` to `[0.0, 1.0]`.
- `[segment.rs:segments_intersect]` Uses exact integer `orient2d` predicates for crossings and collinear endpoint containment (`bbox().contains_point`), rounding parametric `f64` crossing coordinates to `i64` `Point::nm`.
- `[pad.rs:PadCore::from_shape]` Normalizes pad dimensions via `.abs()`, clamps `RoundRect` corner radius to `[0.0, min(hx, hy)]`, aligns `Oval` capsule along the longer axis, uses exact axis-swap/sign-flip for cardinal rotations (`0`, `90_000`, `180_000`, `270_000` mdeg) via `[pad.rs:PadRotation::from_mdeg]`, and treats `Circle` effective rotation as `0` via `[pad.rs:effective_rotation_mdeg]`.
- `[pad.rs:point_to_pad_distance_nm]` All pad distance functions clamp returned distances to `>= 0.0`; overlapping/touching closest-point queries return `distance_nm == 0.0` with `point_a == point_b` at a shared contact/interior witness rounded to `i64` nm via `[pad.rs:PadFrame::local_to_world]`.
- `[polygon.rs:expand_rect_by_nm]` Guards integer bbox expansion with `MAX_SAFE_EXPAND_NM` (`1e18`) and clamps overflow-prone, NaN, or infinite bounds to `[-4e18, 4e18]` nm.
- `[polygon.rs:point_to_indexed_polygon_boundary_closest_nm]` Indexed polygon and filled-polygon queries enforce deterministic lowest-index tie-breaking (`edge_idx`, `(edge_a_idx, edge_b_idx)`, `(ring_idx, edge_idx)`, `(ra, ia, rb, ib)`) for bit-for-bit parity with unindexed queries; `[polygon.rs:indexed_filled_polygon_overlaps_keepout_nm]` and all `indexed_filled_polygon*` functions delegate directly to the `IndexedPolygon` path when `holes().is_empty()`.
- `[polygon.rs:polygon_overlaps_keepout_nm]` Keepout overlap erosion tests measure boundary distance strictly against the keepout boundary (never the polygon boundary) so keyhole seams remain safe.
- `[board.rs:point_to_board_margin_nm]` Signed board-margin contract across `point_to_*`, `segment_to_*`, and `polygon_to_*`: `> 0.0` strictly inside board substrate, `== 0.0` touching/crossing a boundary (or enclosing a cutout with all vertices inside substrate, per `[board.rs:polygon_to_board_margin_nm]`), and `< 0.0` outside the outline or inside a cutout.
- `[board.rs:indexed_polygon_to_board_margin_closest_within_nm]` Returns `Some(SignedMargin)` iff `margin_nm <= max_margin_nm`, sorts `edge_hits` by `(bpoly_idx, pe_idx, be_idx)` (or `(bpoly_idx, ring_idx, pe_idx, be_idx)` in `[board.rs:indexed_filled_polygon_to_board_margin_closest_within_nm]`) for deterministic parity, and performs hole-aware Jordan cutout containment via `fp.contains_point`.

## Side Effects
- None

## Verification
- Run: `cargo test -p pcb-core`
