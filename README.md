# pcb-router-rs

A multi-crate Rust PCB routing workbench designed to explore and compare routing algorithms behind a common domain model, verified by an independent continuous-geometry DRC harness with automatic SVG visualization, and structured for a future Python (PyO3) library interface.

## Workspace Architecture

| Crate | Purpose |
| :--- | :--- |
| `crates/pcb-core` | Canonical `i64` nanometer (`Nm`) geometry, `Board`/`BoardBuilder`, `RoutingSolution`, engine-agnostic `DebugOverlay`, and the pluggable `Router` trait (`Send + Sync`, FFI-friendly owned types). |
| `crates/pcb-drc` | Independent continuous-geometry DRC checker (clearances, keepouts, board edges, trace widths, via geometry & annular rings, no-via-in-pad, same-net drill overlap), union-find electrical connectivity verifier, ratsnest generation, and routing metrics. |
| `crates/pcb-svg` | Standalone dark-theme SVG renderer for boards, per-layer copper, pads, vias, ratsnest, engine debug overlays, and interactive DRC violation callouts. |
| `crates/pcb-harness` | Reusable TDD scenario ladder (9 scenarios from `direct_two_pad` through `offgrid_smd_header`, `bga_escape_3x3`, and `four_layer_crossbar`), DRC assertion helpers, and SVG + HTML gallery emitter. |
| `crates/pcb-router-grid` | First routing engine: multi-layer octilinear (0°/45°/90°) A\* with PathFinder negotiated congestion, Euclidean clearance halos, MST multi-pin routing, and collinear track merging. |
| `crates/pcb-bench` | Static evidence site generator CLI producing a side-by-side comparison dashboard (`index.html`), `metrics.json`, and per-router SVG galleries for GitHub Pages. |

### Planned Crates

- `crates/pcb-router-shape` — Shape-based / gridless router (visibility / push-and-shove).
- `crates/pcb-router-topo` — Topological / rubber-band router over Constrained Delaunay Triangulation.
- `crates/pcb-io` — Specctra `.dsn`/`.ses` and KiCad `.kicad_pcb` interchange.
- `crates/pcb-py` — Python bindings via PyO3 + maturin.

## Running Tests & Generating the Evidence Site

```bash
cargo test --workspace -- --nocapture
cargo run --release -p pcb-bench -- --out target/pcb-pages
```

Every harness test run emits standalone SVGs under `target/pcb-svg/<router-name>/index.html` (override with `PCB_SVG_DIR`). Running `pcb-bench` builds the full comparison dashboard at `target/pcb-pages/index.html` along with `metrics.json`.

On every push to `main`, [`.github/workflows/pages.yml`](.github/workflows/pages.yml) runs `cargo test`, `cargo clippy`, generates the evidence site with `pcb-bench`, and publishes it to GitHub Pages (`https://domesticmouse.github.io/pcb-router-rs/`). Pull requests also upload the rendered evidence site as a workflow artifact.

## Adding a New Routing Engine

1. Create `crates/pcb-router-<style>` depending on `pcb-core` (and `pcb-harness` as a dev-dependency).
2. Implement `pcb_core::Router`.
3. Add `tests/harness.rs`:
   ```rust
   use pcb_harness::assert_suite_clean;

   #[test]
   fn passes_canonical_scenarios() {
       assert_suite_clean(&MyRouter::default());
   }
   ```