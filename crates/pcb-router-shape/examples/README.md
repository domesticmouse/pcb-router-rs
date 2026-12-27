# pcb-router-shape Examples

## Overview

Runnable example binaries for profiling `pcb-router-shape` against KiCad PCB fixtures. Currently provides `shape_profile`, which loads a `.kicad_pcb` fixture, independently times and measures heap usage of `StaticIndex` and `EscapeRails`, routes the board with `ShapeRouter` (or `pcb_pour::PourPipeline`), and reports routing statistics and DRC metrics.

## Interface

- `[shape_profile.rs:main]`: CLI binary entry point (`cargo run --release -p pcb-router-shape --example shape_profile -- [fixture_name] [--pour]`) using dev-dependencies (`pcb-drc`, `pcb-io`, `pcb-pour`) and `pcb-core` (`[Cargo.toml:dev-dependencies]`, `[Cargo.toml:dependencies]`).
- `[shape_profile.rs:fixture_name]`: Optional single positional CLI argument selecting `../../fixtures/kicad/<fixture_name>.kicad_pcb` (defaults to `"sample_breakout"`).
- `[shape_profile.rs:--pour]`: CLI flag routing through `pcb_pour::PourPipeline::new(router)` instead of calling `ShapeRouter::route` directly.
- `[shape_profile.rs:-h]` / `[shape_profile.rs:--help]`: CLI flags printing usage to stderr and returning immediately.

## Invariants

- `[shape_profile.rs:main]` accepts at most one positional `fixture_name` argument; any additional unexpected argument exits with code `2`.
- `[shape_profile.rs:main]` resolves fixtures strictly at `env!("CARGO_MANIFEST_DIR")/../../fixtures/kicad/<fixture>.kicad_pcb` and requires `path.is_file()`, exiting with code `1` otherwise.
- `[shape_profile.rs:main]` always configures `ShapeRouter` with `ShapeConfig { emit_debug_overlay: false, ..ShapeConfig::default() }`.
- `[shape_profile.rs:main]` constructs `StaticIndex::build` and `EscapeRails::build` for isolated timing and `heap_bytes()` measurement and explicitly drops both before routing begins.
- `[shape_profile.rs:main]` treats failures in `load_kicad_pcb_file`, `StaticIndex::build`, `PourPipeline::route`, and `ShapeRouter::route` as fatal and exits with code `1`.

## Side Effects

- `[shape_profile.rs:main]` reads CLI arguments via `std::env::args` and reads the fixture file from disk via `PathBuf::is_file` and `pcb_io::load_kicad_pcb_file`.
- `[shape_profile.rs:main]` writes board summary, index phase timings/heap sizes, routing stats/notes, and DRC metrics to stdout via `println!`.
- `[shape_profile.rs:main]` writes usage and error diagnostics to stderr via `eprintln!` and terminates the process with `std::process::exit(1)` or `std::process::exit(2)` on error.

## Verification

- Run: `cargo test -p pcb-router-shape`
