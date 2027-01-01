# pcb-router-shape Examples

## Overview

Runnable example binaries for profiling `pcb-router-shape` against KiCad PCB fixtures. Currently provides [`shape_profile.rs`](./shape_profile.rs), which loads a `.kicad_pcb` fixture, independently times and measures heap usage of `StaticIndex` and `EscapeRails`, routes the board inside `pcb_harness::with_thread_pool` with `ShapeRouter` (or `pcb_pour::PourPipeline`), computes a 64-bit FNV-1a `solution_digest`, and reports phase timings (`phases:` and optional `route_phases:`), heap usage, routing statistics, solution digest, and DRC metrics.

## Interface

- [`shape_profile.rs:main`](./shape_profile.rs): CLI binary entry point (`cargo run --release -p pcb-router-shape --example shape_profile -- [fixture_name] [--pour] [--threads <N>]`) using dev-dependencies (`pcb-drc`, `pcb-harness`, `pcb-io`, `pcb-pour`) and `pcb-core` ([`Cargo.toml` `dev-dependencies` / `dependencies`](../Cargo.toml)).
- [`shape_profile.rs:fixture_name`](./shape_profile.rs): Optional single positional CLI argument selecting `../../fixtures/kicad/<fixture_name>.kicad_pcb` (defaults to `"sample_breakout"`).
- [`shape_profile.rs:--pour`](./shape_profile.rs): CLI flag routing through `pcb_pour::PourPipeline::new(router)` instead of calling `ShapeRouter::route` directly.
- [`shape_profile.rs:--threads`](./shape_profile.rs) (`--threads <N>` / `--threads=<N>`, parsed via [`shape_profile.rs:parse_threads_arg`](./shape_profile.rs)): Optional thread count passed to `pcb_harness::with_thread_pool(NonZeroUsize::new(threads), ...)` (defaults to `1`; `0` lets Rayon auto-size).
- [`shape_profile.rs:-h`](./shape_profile.rs) / [`shape_profile.rs:--help`](./shape_profile.rs): CLI flags printing usage to stderr and returning immediately.

## Invariants

- [`shape_profile.rs:main`](./shape_profile.rs) accepts at most one positional `fixture_name` argument; any additional unexpected argument, missing `--threads` value, or non-`usize` `--threads` value (via [`shape_profile.rs:parse_threads_arg`](./shape_profile.rs)) exits with code `2`.
- [`shape_profile.rs:main`](./shape_profile.rs) resolves fixtures strictly at `env!("CARGO_MANIFEST_DIR")/../../fixtures/kicad/<fixture>.kicad_pcb` and requires `path.is_file()`, exiting with code `1` otherwise.
- [`shape_profile.rs:main`](./shape_profile.rs) always configures `ShapeRouter` with `ShapeConfig { emit_debug_overlay: false, ..ShapeConfig::default() }` and runs routing inside `pcb_harness::with_thread_pool`.
- [`shape_profile.rs:main`](./shape_profile.rs) delegates isolated `StaticIndex` and `EscapeRails` timing and `heap_bytes()` measurement to `pcb_router_shape::bench_support::probe_setup` (which drops both before returning).
- [`shape_profile.rs:main`](./shape_profile.rs) treats failures in `load_kicad_pcb_file`, `probe_setup`, `PourPipeline::route`, and `ShapeRouter::route` as fatal and exits with code `1`.

## Side Effects

- [`shape_profile.rs:main`](./shape_profile.rs) reads CLI arguments via `std::env::args` and reads the fixture file from disk via `PathBuf::is_file` and `pcb_io::load_kicad_pcb_file`.
- [`shape_profile.rs:main`](./shape_profile.rs) writes board summary, index phase timings/heap sizes, `route_phases:` timings (when `output.stats.phases` is non-empty), routing stats (including the 64-bit FNV-1a [`shape_profile.rs:solution_digest`](./shape_profile.rs) `digest=<16-hex>`), notes, and DRC metrics to stdout via `println!`.
- [`shape_profile.rs:main`](./shape_profile.rs) writes usage and error diagnostics to stderr via `eprintln!` and terminates the process with `std::process::exit(1)` or `std::process::exit(2)` on error.

## Verification

- Run: `cargo test -p pcb-router-shape`
