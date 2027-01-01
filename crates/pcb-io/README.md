# `pcb-io`

## Overview
KiCad (`.kicad_pcb` / `.kicad_pro`) board and reference-routing importer and surgical `.kicad_pcb` round-trip exporter crate for `pcb-router-rs`, providing S-expression parsing, geometry normalization, hierarchical design-rule resolution into `pcb-core` types, and token-preserving write-back export.

## Subdirectories & Boundaries
- [`Cargo.toml`](./Cargo.toml) - Crate manifest (`pcb-io`, depending on `pcb-core`, `serde`, `serde_json`, `thiserror`, and `winnow`; `pcb-drc` and `proptest` dev-only).
- `src`: [./src/README.md](./src/README.md) - Crate root exports, KiCad board loader/parser (`kicad.rs`), surgical `.kicad_pcb` exporter (`kicad_export.rs`), iterative S-expression parser (`sexpr.rs`), and internal KiCad element/geometry/rule submodules ([`./src/kicad/README.md`](./src/kicad/README.md)).
- `tests/` - Integration, export, and property-based parser tests: [`tests/kicad.rs`](./tests/kicad.rs), [`tests/kicad_export.rs`](./tests/kicad_export.rs), and [`tests/proptest_sexpr.rs`](./tests/proptest_sexpr.rs).
