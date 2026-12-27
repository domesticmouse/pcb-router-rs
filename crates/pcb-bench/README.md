# pcb-bench

## Overview
Workspace binary crate generating the static HTML/SVG/JSON routing evidence dashboard for GitHub Pages (`Cargo.toml` package `pcb-bench`).

## Subdirectories & Boundaries
- `src`: [./src/README.md](./src/README.md) - Binary entry point (`main.rs`) and Askama HTML dashboard renderer (`dashboard.rs`) driving registered routers over synthetic scenarios and KiCad fixtures to emit `metrics.json`, `index.html`, `.nojekyll`, and SVG artifacts.
