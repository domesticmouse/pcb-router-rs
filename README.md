# pcb-router-rs

A multi-crate Rust PCB routing workbench designed to explore and compare routing algorithms behind a common domain model, verified by an independent continuous-geometry DRC harness with automatic SVG visualization, and structured for a future Python (PyO3) library interface.

## Workspace Architecture

| Crate | Purpose |
| :--- | :--- |
| `crates/pcb-core` | Canonical `i64` nanometer (`Nm`) geometry (`Point`, `Rect`, `Polygon`), `Board`/`BoardBuilder`, `RoutingSolution` (tracks, vias, filled zones), engine-agnostic `DebugOverlay`, and the pluggable `Router` trait (`Send + Sync`, FFI-friendly owned types). |
| `crates/pcb-drc` | Independent continuous-geometry DRC checker (clearances, rectangular/polygonal keepouts, non-rectangular board edges & cutouts, rotated/oval/roundrect pads, trace widths, via geometry & annular rings, no-via-in-pad, same-net drill overlap), union-find electrical connectivity verifier (including filled copper zones), ratsnest generation, and routing metrics. |
| `crates/pcb-io` | KiCad 6–10 `.kicad_pcb` and `.kicad_pro` importer (extracts unrouted `Board` + existing reference `RoutingSolution` with arcs, cutouts, rotated/oval/roundrect pads, keepouts, and copper pours). |
| `crates/pcb-svg` | Standalone dark-theme SVG renderer for boards, non-rectangular outlines/cutouts, filled copper pours, per-layer copper, pads, vias, ratsnest, engine debug overlays, and interactive DRC violation callouts. |
| `crates/pcb-harness` | Reusable TDD scenario ladder (9 canonical scenarios), `.kicad_pcb` fixture loader & reference-comparison runner (`fixtures/kicad/`), DRC assertion helpers, and SVG + HTML gallery emitter. |
| `crates/pcb-router-grid` | First routing engine: multi-layer octilinear (0°/45°/90°) A\* with PathFinder negotiated congestion, Euclidean clearance halos, MST multi-pin routing, and collinear track merging. |
| `crates/pcb-bench` | Static evidence site generator CLI producing a side-by-side comparison dashboard (`index.html`), `metrics.json`, canonical scenario galleries, and KiCad fixture comparisons against existing routed copper for GitHub Pages. |

### Planned Crates

- `crates/pcb-router-shape` — Shape-based / gridless router (visibility / push-and-shove).
- `crates/pcb-router-topo` — Topological / rubber-band router over Constrained Delaunay Triangulation.
- Specctra `.dsn`/`.ses` interchange in `crates/pcb-io`.
- `crates/pcb-py` — Python bindings via PyO3 + maturin.

### Dependency Policy

External crates are welcome where they remove maintenance burden, prevent format/parsing edge-case bugs, or avoid reimplementing complex algorithms:

- **`pcb-core`:** Keep minimal (e.g., `thiserror`, optional `serde` behind a feature flag) so FFI and downstream embedding stay light; keep exact `i64`/`i128` nanometer geometry custom.
- **I/O, harness, & CLI (`pcb-io`, `pcb-harness`, `pcb-bench`):** Prefer standard ecosystem crates (`serde`/`serde_json`, `clap`, `thiserror`, `winnow`, `rayon`) over hand-rolled parsers, serializers, and CLI loops.
- **Router engines (`pcb-router-*`):** Adopt focused crates where they save substantial complexity or improve hot-path performance (e.g., `rustc-hash`, `bitflags`, `spade`, `rstar`, `i_overlay`).
- **`[dev-dependencies]`:** Open for testing and benchmarking ergonomics (e.g., `proptest`, `divan`/`criterion`).
- **Workspace hygiene:** Pin shared versions in `[workspace.dependencies]` in root `Cargo.toml`, keep `unsafe_code = "forbid"` on workspace crates, and pass `--locked` in CI.

## Running Tests & Generating the Evidence Site

```bash
cargo test --workspace -- --nocapture
cargo run --release -p pcb-bench -- --out target/pcb-pages
```

Every harness test run emits standalone SVGs under `target/pcb-svg/<router-name>/index.html` (override with `PCB_SVG_DIR`). Running `pcb-bench` builds the full comparison dashboard at `target/pcb-pages/index.html` along with `metrics.json`.

### Adding KiCad `.kicad_pcb` Fixtures

Drop routed KiCad 6–10 `.kicad_pcb` files (and optional sibling `.kicad_pro` files) into [`fixtures/kicad/`](fixtures/kicad/README.md). They are automatically discovered by both `cargo test` and `pcb-bench`, which evaluate your existing routing as a `kicad-reference` baseline and compare every router on pass/fail, wirelength (`mm` / `%`), via delta, DRC count, solve time, and side-by-side SVGs.

On every push to `main`, [`.github/workflows/pages.yml`](.github/workflows/pages.yml) runs `cargo test`, `cargo clippy`, generates the evidence site with `pcb-bench`, and publishes it to GitHub Pages (`https://domesticmouse.github.io/pcb-router-rs/`). Pull requests also upload the rendered evidence site as a workflow artifact.

### Mutation Testing

[`.cargo/mutants.toml`](.cargo/mutants.toml) configures [`cargo-mutants`](https://mutants.rs/) for the four core logic crates (`pcb-core`, `pcb-drc`, `pcb-io`, and `pcb-router-grid`), skipping the two disk-heavy 10-fixture KiCad tests while keeping all unit tests and canonical scenarios active.

```bash
cargo install --locked cargo-mutants

# Test only mutants touched by your current branch diff
git diff main...HEAD > git.diff
cargo mutants --in-diff git.diff

# Or target a single crate
cargo mutants --package pcb-core
```

[`.github/workflows/mutants.yml`](.github/workflows/mutants.yml) runs `cargo mutants --in-diff` on pull requests and a 4-shard round-robin full sweep weekly (and on manual `workflow_dispatch`, with an optional `package` input).

### Git Pre-Commit Hook

Enable the repository's pre-commit formatting hook (`cargo fmt --all -- --check`) once per clone:

```bash
git config core.hooksPath .githooks
```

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