# `pcb-router-shape/src/post_opt`

## Overview

Submodules implementing the 3-stage post-PathFinder optimization pipeline for `pcb-router-shape`, orchestrated and re-exported to callers through [`../post_opt.rs`](../post_opt.rs). Keeps public constants, configuration/stats/context types, `OptEdge`/`OptVia`, `StrictPourDynamicEvaluator`, `optimize_net`, shared legality/anchor/adjacency helpers, and canonicalization in the façade [`../post_opt.rs`](../post_opt.rs) while separating the three optimization stages and unit/mutation test suites into focused Rust 2018+ submodules (zero `mod.rs`).

## Interface

- [`cleanup.rs:run_local_cleanup`](./cleanup.rs), [`cleanup.rs:merge_collinear_edges`](./cleanup.rs), [`cleanup.rs:prune_dangling_spurs`](./cleanup.rs) (`pub(super)`) — Stage 1 always-on local geometry cleanup: single-pass mutable-adjacency collinear merge (`O(E log E)`), topological leaf-peeling dangling-spur pruning (`O(E)`), and farthest-first 1- and 2-segment exact octilinear shortcutting (`shortcut_unanchored_chains`).
- [`via_min.rs:run_via_minimization`](./via_min.rs), [`via_min.rs:try_promote_one_via_pair`](./via_min.rs), [`via_min.rs:find_promoted_bridge_on_layer`](./via_min.rs), [`via_min.rs:via_contacts_plane_trunk`](./via_min.rs), [`via_min.rs:via_touched_layers`](./via_min.rs), [`via_min.rs:via_has_fixed_contact`](./via_min.rs), [`via_min.rs:evaluate_chain_cost_nm`](./via_min.rs) (`pub(super)`) — Stage 2 toggleable via minimization: coaxial/dangling via removal, copper **Electrical Contact** layer queries, Hybrid C2 chain cost evaluation, and via-pair promotion (direct 1-/2-segment shortcut or `500`-pop single-layer A\* fallback).
- [`spread.rs:run_trace_spreading`](./spread.rs), [`spread.rs:SlideGeometry`](./spread.rs), [`spread.rs:TripletEndpoints`](./spread.rs), [`spread.rs:triplet_length_nm`](./spread.rs), [`spread.rs:triplet_pour_penalty`](./spread.rs), [`spread.rs:bsearch_slide_limit`](./spread.rs), [`spread.rs:update_edge_endpoints_with_adj`](./spread.rs) (`pub(super)`) — Stage 3 toggleable trace spreading / corridor centering: up to `2` passes of exact integer octilinear slides via `8`-step 3-segment binary search capped at `min(2 * clearance, 1.0 mm)` with in-place `CoarseBinGrid` and adjacency updates.
- [`tests.rs`](./tests.rs) (`#[cfg(test)]`) — extracted unit-test suite covering collinear merging, spur pruning, 1-/2-segment shortcutting, via minimization, trace spreading, canonicalization, and chain cost evaluation.
- [`mutation_tests.rs`](./mutation_tests.rs) (`#[cfg(test)]`) — extracted mutation-testing boundary suite covering anchor filtering, `SlideGeometry` / `bsearch_slide_limit` / triplet bounds, via contact radii, antipad live-via exclusion, and linear-time pass invariants.

## Invariants

- Every mutating edit across [`cleanup.rs`](./cleanup.rs), [`via_min.rs`](./via_min.rs), and [`spread.rs`](./spread.rs) gates candidate segments through [`../post_opt.rs:PostOptContext::is_segment_fully_legal`](../post_opt.rs), preserves immutable anchors ([`../post_opt.rs:compute_net_anchors`](../post_opt.rs)) and **Neckdown** stubs (`track.width != target_width`), enforces non-increasing ADR-0011 pour-crossing penalty, and keeps `edges`/`vias` 1-to-1 synchronized with `CoarseBinGrid`.
- [`via_min.rs:via_touched_layers`](./via_min.rs) queries `dyn_idx` and `static_idx` with copper **Electrical Contact** radii (`width/2 + via_r + CONTACT_EPS_NM` / `via_r + CONTACT_EPS_NM`); [`via_min.rs:try_promote_one_via_pair`](./via_min.rs) excludes both live candidate vias from `antipad_web_penalty_nm` to prevent self-counting.
- [`spread.rs:run_trace_spreading`](./spread.rs) ends with collinear merging only (no re-shortcutting) so corridor centering is preserved.

## Side Effects

- Mutates caller-owned `CoarseBinGrid`, `AstarScratch`, `edges`/`vias`, `PostOptStats`, and narrowphase/dynamic counters in place; no filesystem, network, environment, global-state, or stdio I/O.

## Verification

- Run: `cargo test -p pcb-router-shape post_opt`
