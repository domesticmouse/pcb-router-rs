# pcb-trace

## Overview

`std`-only workspace crate providing an in-memory indexed routing timeline (`TimelineStore`), owned `'static` frame snapshots (`FrameSnapshot`), and a synchronous `RouteObserver` recorder (`RecordingObserver`) for `pcb-router-rs`.

## Responsibilities & Public API

- **`TimelineStore`:** Records incremental `pcb_core::RouteEvent` deltas (`PhaseStarted`, `IterationStarted`, `NetRouted`, `NetRippedUp`, `LockedCopperAdded`, `PoursUpdated`) without duplicating untouched nets on each step.
  - Per-net revision lists (`Vec<(usize, Option<Arc<NetCopper>>)>`) indexed via `HashMap<NetId, usize>` support `O(1)` amortized event ingestion and fast bidirectional random-access seeks via `TimelineStore::frame_at(event_idx)`.
  - Per-zone `Arc<FilledZone>` deduplication (`push` and `push_deduped_pours`) reuses unchanged copper pour zones across incremental refills.
  - `TimelineStore::from_static_solution(board, solution, phase)` constructs a 1-frame store for read-only reference copper (preserving unnetted or unknown-`NetId` copper in `locked_copper_revisions`).
- **`EventMeta` & `EventKind`:** Allocation-free `Copy` per-event metadata for on-demand UI label formatting.
- **`RecordingObserver`:** `RouteObserver` adapter that pushes every observed event directly into a `TimelineStore`.

## Invariants

- Depends solely on `pcb-core` (`std`-only, zero external runtime dependencies).
- Enforces `unsafe_code = "forbid"` and `#![warn(missing_docs)]`.
- Included in the main workspace (`ubuntu-latest` CI and `cargo-mutants`).
