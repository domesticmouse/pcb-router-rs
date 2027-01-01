# pcb-bench

## Overview
Workspace binary crate generating the static HTML/SVG/JSON routing evidence dashboard for GitHub Pages ([`Cargo.toml`](./Cargo.toml) package `pcb-bench`).

## Subdirectories & Boundaries
- `src`: [./src/README.md](./src/README.md) - Binary entry point ([`main.rs`](./src/main.rs)), CLI argument parsing ([`cli.rs`](./src/cli.rs)), `metrics.json` serialization ([`metrics.rs`](./src/metrics.rs)), and Askama HTML dashboard renderer ([`dashboard.rs`](./src/dashboard.rs)) driving registered routers over synthetic scenarios and KiCad fixtures to emit `metrics.json`, `index.html`, `.nojekyll`, and SVG artifacts.
- `templates`: [./templates/](./templates/) - Compile-time Askama HTML templates for the evidence dashboard ([`dashboard.html`](./templates/dashboard.html), [`partials/drc_details.html`](./templates/partials/drc_details.html), [`partials/filter_bar.html`](./templates/partials/filter_bar.html)).
- `tests`: [./tests/](./tests/) - Integration tests ([`determinism.rs`](./tests/determinism.rs)) verifying bit-identical `1T == 4T` determinism across KiCad fixtures.
