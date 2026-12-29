# `pcb-svg`

## Overview
Standalone SVG visualization crate for rendering PCB boards, routed copper layers, debug overlays, ratsnest links, and DRC violations.

## Subdirectories & Boundaries
- [`Cargo.toml`](./Cargo.toml) - Crate manifest (`pcb-svg`, depending on `pcb-core` and `pcb-drc`).
- `src`: [./src/README.md](./src/README.md) - SVG rendering entry point (`render_svg`), rendering options (`SvgOptions`, `PadLabelMode`), and re-exports of the canonical stackup layer color palette defined in [`../pcb-core/src/color.rs`](../pcb-core/src/color.rs).
