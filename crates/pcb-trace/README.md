# `pcb-trace`

## Overview
`std`-only workspace crate providing an in-memory indexed routing timeline (`TimelineStore`), owned `'static` frame snapshots (`FrameSnapshot`), allocation-free event metadata with on-demand label formatting (`EventMeta`, `format_phase`), and a synchronous `RouteObserver` recorder (`RecordingObserver`) for `pcb-router-rs`.

## Subdirectories & Boundaries
- [`Cargo.toml`](./Cargo.toml) - Workspace crate manifest (`pcb-trace`, depending solely on `pcb-core` at runtime with `proptest` dev-only, inheriting workspace lints including `unsafe_code = "forbid"`).
- [`src/lib.rs`](./src/lib.rs) - Complete crate implementation (`#![warn(missing_docs)]`) containing all timeline types, pour deduplication, label formatting, observer adapter, and unit tests.
- `tests/` - Property-based timeline compaction and seeking tests: [`tests/proptest_timeline.rs`](./tests/proptest_timeline.rs).

## Interface
- [`src/lib.rs:NetCopper`](./src/lib.rs): `pub struct NetCopper { pub tracks: Vec<Track>, pub vias: Vec<Via> }` — owned copper geometry for a single net or an immutable locked-copper chunk.
- [`src/lib.rs:EventKind`](./src/lib.rs): `pub enum EventKind` (`PhaseStarted`, `IterationStarted`, `NetRouted`, `NetRippedUp`, `LockedCopperAdded`, `PoursUpdated`).
- [`src/lib.rs:format_phase`](./src/lib.rs): `pub const fn format_phase(phase: RoutePhase) -> &'static str` — maps `RoutePhase` variants to human-readable display names (`"Plane Fanout"`, `"Signal Routing"`, `"Post-Opt"`, `"Pour Fill"`, `"Pour Stitch"`, `"Stranded Recovery"`).
- [`src/lib.rs:EventMeta`](./src/lib.rs): `Copy` per-event metadata (`index`, `phase`, `iteration`, `net`, `conflicting_nets`, `unrouted_nets`, `kind`) with `EventMeta::format_label(&self, board: Option<&Board>) -> String` for on-demand timeline label formatting (including conflict/unrouted counts on `IterationStarted`).
- [`src/lib.rs:TimelineLimits`](./src/lib.rs): Retention cap (`max_events`, with `UNBOUNDED`, `DESKTOP` = `16_384`, and `WASM` = `4_096` presets) governing 25%-chunk folded-baseline compaction.
- [`src/lib.rs:FrameSnapshot`](./src/lib.rs): Owned `'static` snapshot (`nets: Vec<Arc<NetCopper>>`, `locked: Vec<Arc<NetCopper>>`, `pours: Vec<Arc<FilledZone>>`, `pour_revision: usize`).
- [`src/lib.rs:TimelineStore`](./src/lib.rs): Indexed timeline store exposing `new(board)`, `with_limits(board, limits)`, `from_static_solution(board, solution, phase)`, `push(event)`, `push_deduped_pours(zones)`, `frame_at(index)`, `event_meta(index)`, `len()`, `is_empty()`, `evicted_count()`, `total_events()`, and `limits()`.
- [`src/lib.rs:RecordingObserver`](./src/lib.rs): `RouteObserver` adapter (`RecordingObserver::new(&mut TimelineStore)`) pushing every received `RouteEvent` directly into a `TimelineStore`.

## Invariants
- Depends solely on `pcb-core` (`std`-only, zero external runtime dependencies); enforces `unsafe_code = "forbid"` and `#![warn(missing_docs)]`; included in the main workspace (`ubuntu-latest` CI and `cargo-mutants`).
- [`src/lib.rs:TimelineStore::push`](./src/lib.rs): Records incremental `RouteEvent` deltas keyed by monotonic global event index (`evicted_count() + len()`) in per-net revision lists indexed via `HashMap<NetId, usize>` for `O(1)` amortized ingestion; unknown `NetId`s are still indexed in `events` metadata without modifying copper slots; `PhaseStarted` resets `current_iteration` to `None`; `IterationStarted` preserves `conflicting_nets` and `unrouted_nets`; empty `LockedCopperAdded` chunks are omitted from `locked_copper_revisions`; `PoursUpdated` deduplicates unchanged `Arc<FilledZone>` instances against the latest pour revision and skips pushing a new `pour_revisions` entry (avoiding a `pour_revision` bump) when the resulting slice is `Arc::ptr_eq`-identical.
- [`src/lib.rs:TimelineStore::with_limits`](./src/lib.rs): Clamps `max_events == 0` to `1`; when `events.len() > max_events`, compacts the oldest `(events.len() / 4).max(1)` events in one amortized pass, folding latest per-net, locked-copper, and pour revisions into a baseline snapshot and releasing shadowed/unreferenced `Arc`s while preserving monotonic `EventMeta::index`, `evicted_count()`, `total_events()`, and `pour_revision`.
- [`src/lib.rs:TimelineStore::from_static_solution`](./src/lib.rs): Constructs a 1-frame store (`len() == 1`, `EventKind::PhaseStarted`) preserving unnetted (`NetId(0)`) or unknown-`NetId` copper in `locked_copper_revisions` so no reference copper is dropped.
- [`src/lib.rs:TimelineStore::frame_at`](./src/lib.rs): Accepts 0-based window indices (`0..len()`), maps them onto monotonic global indices (`evicted_count().saturating_add(index)`), and reconstructs full board copper from folded baselines plus `partition_point` lookups over per-net, locked-copper, and pour revision lists; returns `FrameSnapshot::default()` when empty and clamps out-of-bounds indices to the final retained event; `pour_revision` is `0` before any pours exist and increments by `1` per distinct `PoursUpdated`.
- [`src/lib.rs:EventMeta::format_label`](./src/lib.rs): Resolves net names via `board.and_then(|b| b.net(id))` with `"Net <id>"` fallback when `board` is `None` or the net is absent.

## Side Effects
- None (pure in-memory recording and snapshot reconstruction).

## Verification
- Run: `cargo test -p pcb-trace`
