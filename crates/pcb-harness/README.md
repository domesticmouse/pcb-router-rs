# pcb-harness

## Overview
Workspace crate providing the test-driven PCB routing scenario suite (9 un-poured core scenarios and 6 copper-pour scenarios), KiCad fixture loading and reference comparison, DRC assertion helpers, and SVG/HTML gallery generation ([`Cargo.toml`](./Cargo.toml) package `pcb-harness`).

## Subdirectories & Boundaries
- [`Cargo.toml`](./Cargo.toml) - Crate manifest (`pcb-harness`, depending on `pcb-core`, `pcb-drc`, `pcb-io`, `pcb-svg`, `rayon`, `serde`, `serde_json`, and `tempfile`; `pcb-pour`, `pcb-router-grid`, and `pcb-router-shape` dev-only).
- `src`: [./src/README.md](./src/README.md) - Core library exporting `HarnessConfig`, scenario constructors (`scenarios`), KiCad fixture loaders and expectation checks (`fixtures`), `kicad-cli` DRC verification (`kicad_cli.rs`), suite runners, DRC assertions, and HTML/SVG gallery generation.
- `tests/` - Integration tests for neckdown / width-fidelity budgets and external `kicad-cli` verification: [`tests/neckdown.rs`](./tests/neckdown.rs) and [`tests/kicad_cli_verify.rs`](./tests/kicad_cli_verify.rs).
