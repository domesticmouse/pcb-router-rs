# `pcb-io`

## Overview
KiCad (`.kicad_pcb` / `.kicad_pro`) board and reference-routing importer crate for `pcb-router-rs`, providing S-expression parsing, geometry normalization, and hierarchical design-rule resolution into `pcb-core` types.

## Subdirectories & Boundaries
- `src`: [./src/README.md](./src/README.md) - Crate root exports, KiCad board loader/parser (`kicad.rs`), iterative S-expression parser (`sexpr.rs`), and internal KiCad element/geometry/rule submodules (`./src/kicad/README.md`).
