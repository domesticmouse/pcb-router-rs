# `pcb-pour/src/emi`

## Overview
Submodules for `pcb-pour`'s EMI and return-path stitching passes (ADR-0010): spatial pour/power-web indices and live-pour contact bitmasks ([`index.rs`](./index.rs)), Pass 1 return-path vias ([`return_path.rs`](./return_path.rs)), Pass 2 closed-loop edge/cutout via fence ([`fence.rs`](./fence.rs)), Pass 4 sparse-board stitching via floor ([`sparse_floor.rs`](./sparse_floor.rs)), and unit tests ([`tests.rs`](./tests.rs)). Orchestrated from [`../emi.rs`](../emi.rs), which retains `EmiPassKind`, `TaggedEmiVia`, `EmiStitchOutcome`, `EmiContext`, `EmiPassState`, `run_emi_stitching_tagged`, target-net resolution, and Pass 3 stitch-grid placement.

## Interface
- [`index.rs:LayerMask`](./index.rs), [`index.rs:ContactMaskTable`](./index.rs), [`index.rs:NetPourIndex`](./index.rs), [`index.rs:ForeignPowerZoneIndex`](./index.rs), [`index.rs:has_same_net_contact_within`](./index.rs) (`pub(super)`) — Inline-`u64` (with `Vec<u64>` >64-layer fallback) copper-layer bitsets, precomputed live-pour **Electrical Contact** contact-mask tables, indexed poured-zone lookup, foreign `LayerRole::Power` anti-pad web checks, and same-net via/THT deduplication queries.
- [`return_path.rs:run_return_path_pass`](./return_path.rs), [`return_path.rs:adjacent_reference_layers`](./return_path.rs) (`pub(super)`) — Pass 1 return-path via placement near layer-transitioning signal **Through-Vias**.
- [`fence.rs:run_via_fence_pass`](./fence.rs), [`fence.rs:ClosedLoop`](./fence.rs), [`fence.rs:build_fence_loops`](./fence.rs), [`fence.rs:fence_loop_subdivision`](./fence.rs), [`fence.rs:fence_slide_deltas`](./fence.rs), [`fence.rs:normalize_contour_start`](./fence.rs), [`fence.rs:FENCE_SLIDE_STEPS`](./fence.rs) (`pub(super)`) — Pass 2 closed-loop outer-perimeter and optional cutout via-fence synthesis with uniform `ceil` subdivision and bounded perimeter sliding.
- [`sparse_floor.rs:run_sparse_floor_pass`](./sparse_floor.rs) (`pub(super)`) — Pass 4 sparse-board **Stitching Via** floor ensuring eligible multi-layer poured nets reach `min_vias` cross-layer **Through-Vias** via farthest-point max-margin sampling with `min_spacing` → `min_spacing / 2` → unconstrained legal overlap relaxation.
- [`tests.rs`](./tests.rs) — `#[cfg(test)]` unit-test suite covering target-net resolution, contact masks, power-web anti-pad checks, Pass 1–4 placement, budgets, and edge cases.

## Invariants
- [`index.rs:ContactMaskTable::build`](./index.rs), [`index.rs:has_same_net_contact_within`](./index.rs): Precomputes live-pour **Electrical Contact** masks via `via_touches_zone_poly` / `pad_touches_zone_poly` so Pass 1–3 dedup predicates honor **Via Spans**, `PadConnection::None`, unflashed THT solid-flood contact, and clipped thermal spokes.
- [`index.rs:ForeignPowerZoneIndex::is_safe`](./index.rs): Checks candidate EMI vias against every foreign `LayerRole::Power` zone boundary and earlier newly placed EMI vias (`via_idx >= base_vias_len` via `DynamicCopperIndex`) so circumscribed anti-pads never pinch copper below `min_thickness + 16.0 nm`.
- [`return_path.rs:run_return_path_pass`](./return_path.rs): Normalizes full-stackup signal **Through-Vias** via `via.is_through(top_layer, bottom_layer)` and orders candidate tasks deterministically by `(sig_pos.x, sig_pos.y, ref_net, sig_net)`.
- [`fence.rs:fence_loop_subdivision`](./fence.rs), [`fence.rs:build_fence_loops`](./fence.rs): Uses saturating inset arithmetic and uniform closed-loop `ceil` subdivision (`n = ceil(total_len / spacing).max(1)`, `effective_step = total_len / n`, `max_slide = effective_step * 0.25`, `dedup_r = spacing / 2` when `n == 1` else `effective_step / 2`).

## Side Effects
- [`return_path.rs:run_return_path_pass`](./return_path.rs), [`fence.rs:run_via_fence_pass`](./fence.rs), [`sparse_floor.rs:run_sparse_floor_pass`](./sparse_floor.rs): Append accepted vias to caller-owned `EmiPassState` (leaving caller `base_vias` untouched for Stage 3b gating).

## Verification
- Run: `cargo test -p pcb-pour`
