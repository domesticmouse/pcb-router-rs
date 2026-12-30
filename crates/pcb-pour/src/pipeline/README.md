# `pcb-pour/src/pipeline`

## Overview
Submodules for `pcb-pour`'s composable routing pipeline wrappers (ADR-0008, ADR-0010, ADR-0012): post-routing wrapper [`PostPourRouter`](./post_pour.rs), shared Stage 3b EMI connectivity non-regression gate / bisection and observer diff helpers ([`emi_gate.rs`](./emi_gate.rs)), and unit tests ([`tests.rs`](./tests.rs)). Re-exported to callers through [`../pipeline.rs`](../pipeline.rs), which retains [`PourPipeline`](../pipeline.rs), `classify_poured_nets`, and `build_merged_overlay`.

## Interface
- [`post_pour.rs:PostPourRouter`](./post_pour.rs) (`pub struct<R>`, re-exported in [`../pipeline.rs`](../pipeline.rs) and [`../lib.rs`](../lib.rs)) — Post-routing pour, Phase A/B stitching, Tier 1 dog-bone recovery, and gated Stage 3b EMI wrapper around any plain `pcb_core::Router` (`new`, `with_config`, `with_name`, `inner`, `config`, `impl Router`).
- [`emi_gate.rs:pour_err_to_route_err`](./emi_gate.rs) (`pub(crate)`, re-exported in [`../pipeline.rs`](../pipeline.rs)) — Maps `PourError` into `RouteError::RoutingFailed`.
- [`emi_gate.rs:MAX_EMI_BISECT_REFILLS`](./emi_gate.rs), [`emi_gate.rs:EmittedLockedCopper`](./emi_gate.rs), [`emi_gate.rs:emit_non_locked_net_diffs`](./emi_gate.rs), [`emi_gate.rs:partition_emi_suspects`](./emi_gate.rs), [`emi_gate.rs:gate_and_commit_emi_vias`](./emi_gate.rs) (`pub(super)`) — Observer locked-copper multiset tracking, non-locked per-net diff emission (`NetRouted` / `NetRippedUp`), suspect-via anti-pad partitioning, and bounded `ddmin` Stage 3b connectivity non-regression gating.
- [`tests.rs`](./tests.rs) — `#[cfg(test)]` unit-test suite covering `PourPipeline`, `PostPourRouter`, poured-net classification, observer event/cancellation semantics, debug overlay merging, and Stage 3b EMI gating/bisection.

## Invariants
- [`post_pour.rs:PostPourRouter::route`](./post_pour.rs): Short-circuits directly to `self.inner.route(board)` when `board.zones.is_empty()`; otherwise validates `board.validate()?` first and routes Stage 3b EMI through the shared [`emi_gate.rs:gate_and_commit_emi_vias`](./emi_gate.rs) gate.
- [`emi_gate.rs:gate_and_commit_emi_vias`](./emi_gate.rs): Checks cooperative cancellation before every refill, caps suspect-via `ddmin` bisection at `MAX_EMI_BISECT_REFILLS = 8`, falls back cleanly to the last verified non-regressing subset or full rollback, and defers `LockedCopperAdded` / `PoursUpdated` emission until after commit.
- [`emi_gate.rs:EmittedLockedCopper`](./emi_gate.rs), [`emi_gate.rs:emit_non_locked_net_diffs`](./emi_gate.rs): Tracks immutable copper multisets (`TrackMultiKey`, `ViaMultiKey`) so Tier 1–3 per-net event diffs emit in deterministic `NetId` order without double-counting locked copper.

## Side Effects
- [`post_pour.rs:PostPourRouter::route`](./post_pour.rs): Starts `pcb_core::time::ElapsedTimer::start()` spans, invokes the wrapped `Router`, and appends a diagnostic summary line to `RouteStats::notes`.
- [`emi_gate.rs:gate_and_commit_emi_vias`](./emi_gate.rs): Mutates caller `vias`, `state`, `fill_calls`, and optional `EmittedLockedCopper` on verified commit, and delivers `RouteObserver` events when `wants_events(observer)` is `true`.

## Verification
- Run: `cargo test -p pcb-pour`
