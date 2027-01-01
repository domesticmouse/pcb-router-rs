# pcb-router-rs

## System Overview

A multi-crate Rust PCB routing workbench designed to explore and compare routing algorithms behind a common domain model, verified by an independent continuous-geometry DRC harness with automatic SVG visualization, and structured for a future Python (PyO3) library interface.

## Subdirectories & System Boundaries

- `crates`: [./crates/README.md](./crates/README.md) - All 12 workspace crates (plus the excluded `pcb-ui` macOS desktop viewer, `pcb-tui` terminal workbench, and `pcb-wasm` WebAssembly bridge) implementing the domain model, routing timeline, DRC verifier, KiCad I/O, SVG renderer, copper-pour pipeline, grid and shape-based routers, shared workbench state, test harness, benchmark site generator, and Criterion microbenchmarks:
  - `crates/pcb-core`: [./crates/pcb-core/README.md](./crates/pcb-core/README.md) - Canonical `i64` nanometer (`Nm`) geometry (`Point`, `Rect`, `Polygon`), BVH spatial indices, distance/margin kernels, `Board`/`BoardBuilder`, `RoutingSolution` (tracks, vias, filled zones), engine-agnostic `DebugOverlay`, opt-in `RouteObserver`/`RouteEvent`/`RoutePhase` observation seam, seeding helpers, and pluggable `Router` / `SeededRouter` traits (`Send + Sync`).
  - `crates/pcb-trace`: [./crates/pcb-trace/README.md](./crates/pcb-trace/README.md) - `std`-only in-memory indexed routing timeline (`TimelineStore`), owned `FrameSnapshot` random-access seeking, per-zone pour deduplication, and `RecordingObserver`.
  - `crates/pcb-drc`: [./crates/pcb-drc/README.md](./crates/pcb-drc/README.md) - Independent continuous-geometry DRC checker (clearances, rectangular/polygonal keepouts, non-rectangular board edges & cutouts, rotated/oval/roundrect pads, trace widths, via geometry & annular rings, no-via-in-pad, same-net drill overlap), union-find electrical connectivity verifier (including filled copper zones), dead-copper & stitching-via classification, ratsnest generation, and routing metrics.
  - `crates/pcb-io`: [./crates/pcb-io/README.md](./crates/pcb-io/README.md) - KiCad 6–10 `.kicad_pcb` and `.kicad_pro` importer with a zero-copy iterative S-expression parser (extracts unrouted `Board` + existing reference `RoutingSolution` with arcs, cutouts, rotated/oval/roundrect pads, keepouts, and copper pours) plus surgical `.kicad_pcb` round-trip export (`export_kicad_pcb_file`, `export_kicad_pcb_str`, `KicadExportOptions`, including opt-in `emit_zone_fills` keyhole-seam pour serialization).
  - `crates/pcb-svg`: [./crates/pcb-svg/README.md](./crates/pcb-svg/README.md) - Standalone dark-theme SVG renderer for boards, non-rectangular outlines/cutouts, filled copper pours, per-layer copper, pads, vias, ratsnest, engine debug overlays, and interactive DRC violation callouts.
  - `crates/pcb-pour`: [./crates/pcb-pour/README.md](./crates/pcb-pour/README.md) - Exact-integer copper pour filler (`i_overlay`), dead-copper pruner, inner-plane SMD fanout, cross-layer pour stitching, 3-tier stranded-pad recovery, default-on return-path & sparse-board stitching (plus opt-in via fence and periodic grid), and `PourPipeline` / `PostPourRouter` wrappers.
  - `crates/pcb-router-grid`: [./crates/pcb-router-grid/README.md](./crates/pcb-router-grid/README.md) - Multi-layer octilinear (0°/45°/90°) grid A* routing engine (`GridRouter`) with PathFinder negotiated congestion, Euclidean clearance halos, neckdown, pour-aware penalties, MST multi-pin routing, and collinear track merging.
  - `crates/pcb-router-shape`: [./crates/pcb-router-shape/README.md](./crates/pcb-router-shape/README.md) - Gridless continuous strictly-octilinear routing engine (`ShapeRouter`) with Hybrid C2 A*, PathFinder negotiated congestion, uninflated R-tree/coarse-bin spatial indices, zero-slack narrowphase legality, escape rails, and post-routing optimization.
  - `crates/pcb-harness`: [./crates/pcb-harness/README.md](./crates/pcb-harness/README.md) - Reusable TDD scenario ladder (9 core + 6 pour scenarios), `.kicad_pcb` fixture loader & reference-comparison runner (`fixtures/kicad/`), DRC assertion helpers, and SVG + HTML gallery emitter.
  - `crates/pcb-bench`: [./crates/pcb-bench/README.md](./crates/pcb-bench/README.md) - Static evidence site generator CLI producing a side-by-side comparison dashboard (`index.html`), `metrics.json`, `.nojekyll`, canonical scenario galleries, and KiCad fixture comparisons against existing routed copper for GitHub Pages.
  - `crates/pcb-microbench`: [./crates/pcb-microbench/README.md](./crates/pcb-microbench/README.md) - Isolated Tier 3 Criterion microbenchmarks for DRC, grid routing, shape routing/kernels, copper pours, and spatial queries.
  - `crates/pcb-workbench`: [./crates/pcb-workbench/README.md](./crates/pcb-workbench/README.md) - Zero-external-dependency shared workbench state (`EngineMode`, `ScrubMode`, `LayerVisibility`, `RunStatus`, `FixtureSelection`), pure-math 2D `Camera`, dark-theme `palette`, `route_observed`, and (`native` feature) local `.kicad_pcb` `BoardLoader`, persistent `RunController` worker, and `RoutingSession` (`session`), shared across `pcb-ui`, `pcb-tui`, and `pcb-wasm` (`default-features = false`).
  - `crates/pcb-ui` (excluded from workspace): [./crates/pcb-ui/README.md](./crates/pcb-ui/README.md) - Interactive GPUI-Kit desktop PCB viewer and live scrubbable routing timeline (`macos-latest` CI via [`.github/workflows/ui.yml`](.github/workflows/ui.yml)).
  - `crates/pcb-tui` (excluded from workspace): [./crates/pcb-tui/README.md](./crates/pcb-tui/README.md) - Interactive full-screen terminal PCB viewer and live scrubbable routing workbench powered by `tgk` + pure-Rust CPU `vello_cpu` (`ubuntu-latest` + `macos-latest` CI via [`.github/workflows/tui.yml`](.github/workflows/tui.yml)).
  - `crates/pcb-wasm` (excluded from workspace): [./crates/pcb-wasm/README.md](./crates/pcb-wasm/README.md) - WebAssembly (`wasm-bindgen`) Web Worker bridge built on `pcb-workbench` (`default-features = false`), providing KiCad board parsing, `earcutr` polygon triangulation, `serde`/`serde_json` wire DTO + WebGL2 SDF/mesh binary encoding, and throttled live routing sessions for `web/` (`ubuntu-latest` CI via [`.github/workflows/web.yml`](.github/workflows/web.yml)).
- `web`: [./web/](./web/) - Self-contained Svelte 5 + TypeScript + Vite 8 + WebGL2 interactive browser PCB viewer (see [ADR-0016](docs/adr/0016-web-frontend-stack-and-js-dependency-policy.md)), built by [`.github/actions/build-web/action.yml`](.github/actions/build-web/action.yml) and published alongside the evidence site at `./viewer/` on GitHub Pages.

### Planned Crates

- `crates/pcb-router-topo` — Topological / rubber-band router over Constrained Delaunay Triangulation.
- Specctra `.dsn`/`.ses` interchange in `crates/pcb-io`.
- `crates/pcb-py` — Python bindings via PyO3 + maturin.

## Global Invariants

- **Workspace safety (`Cargo.toml`):** `unsafe_code = "forbid"` is enforced across all workspace crates (`edition = "2024"`, `resolver = "3"`).
- **Canonical geometry & validation (`crates/pcb-core`):** All coordinates use exact integer nanometers (`i64`, mathematical `+Y` up) with exact `i128` predicates; boards must pass `Board::validate()` (1..=255 unique strictly increasing `LayerId`s, valid outlines/cutouts, positive design rules, unique net/pad IDs) before routing, pouring, or DRC.
- **Deterministic, independent verification (`crates/pcb-drc`, `crates/pcb-pour`, `crates/pcb-router-*`):** Routers (`GridRouter`, `ShapeRouter`) and pour pipelines (`PourPipeline`, `PostPourRouter`) implement `Send + Sync` `pcb_core::Router` with deterministic ordering; `pcb-drc` evaluates continuous-geometry clearances (`1.0 nm` epsilon), keepout tolerances (`10.0 nm` for poured zones), electrical contact (`10.0 nm`), and connectivity independently of router internals.
- **Dependency Policy:** External crates are welcome where they remove maintenance burden, prevent format/parsing edge-case bugs, or avoid reimplementing complex algorithms:
  - **`pcb-core`:** Keep minimal (zero runtime dependencies by default; exact `i64`/`i128` nanometer geometry custom) so FFI and downstream embedding stay light.
  - **I/O, harness, & CLI (`pcb-io`, `pcb-harness`, `pcb-bench`):** Prefer standard ecosystem crates (`serde`/`serde_json`, `clap`, `thiserror`, `winnow`, `rayon`, `askama`) over hand-rolled parsers, serializers, and CLI loops.
  - **Router & pour engines (`pcb-router-*`, `pcb-pour`):** Adopt focused crates where they save substantial complexity or improve hot-path performance (e.g., `rustc-hash`, `i_overlay`).
  - **`[dev-dependencies]`:** Open for testing and benchmarking ergonomics (e.g., `proptest`, `criterion`).
  - **Workspace hygiene:** Pin shared versions in `[workspace.dependencies]` in root `Cargo.toml` and keep `unsafe_code = "forbid"` on workspace crates.

## Global Side Effects

- **Pure library crates (`pcb-core`, `pcb-drc`, `pcb-svg`):** Pure in-memory computation with no filesystem, network, environment, or global-state side effects.
- **Routing & pour engines (`pcb-router-grid`, `pcb-router-shape`, `pcb-pour`):** In-memory routing/pouring plus monotonic clock reads (`pcb_core::time::ElapsedTimer`) for `RouteStats::elapsed_ms`; CLI disk/stdout/stderr I/O in `pcb-router-shape` is confined to `examples/shape_profile.rs`.
- **I/O, harness, CLI, and microbenchmarks (`pcb-io`, `pcb-harness`, `pcb-bench`, `pcb-microbench`):** Read `.kicad_pcb`, `.kicad_pro`, `manifest.json`, and optional `--pour-config` files from disk, and write surgically patched `.kicad_pcb` exports (`pcb-io`); read `PCB_SVG_DIR`, `PCB_HARNESS_JOBS`, `PCB_FIXTURES_DIR`, `PCB_FIXTURE_STRICT`, `PCB_KICAD_CLI`, `PCB_KICAD_VERIFY`, and `GITHUB_*` environment variables; `pcb-harness` optionally invokes `kicad-cli` for external DRC verification; `pcb-bench` spawns `git rev-parse` for metadata; `pcb-harness` and `pcb-bench` write SVGs, HTML galleries/dashboards, `metrics.json`, and `.nojekyll` to output directories; `pcb-microbench` writes Criterion artifacts to `target/criterion`.

## System Verification

- Run: `cargo test`

### Running Tests, Viewers & Generating the Evidence Site

```bash
cargo test --workspace -- --nocapture
cargo run --release -p pcb-bench -- --out target/pcb-pages
cargo run --release -p pcb-bench -- --no-scenarios --no-svg --export-kicad target/kicad-export --export-kicad-fills -j 0
cargo run --release --manifest-path crates/pcb-ui/Cargo.toml
cargo run --release --manifest-path crates/pcb-tui/Cargo.toml
pnpm --dir web install --frozen-lockfile && pnpm --dir web run dev
```

Every harness test run emits standalone SVGs under `target/pcb-svg/<router-name>/index.html` (override with `PCB_SVG_DIR`). Running `pcb-bench` builds the full comparison dashboard at `target/pcb-pages/index.html` along with `metrics.json` (with default-on Return-Path Vias and sparse-board stitching floor per [ADR-0010](docs/adr/0010-emi-and-return-path-via-stitching.md); pass `--emi-stitch` for full Via Fence + periodic grid shielding, or `--no-emi-stitch` to disable all Stage 3b EMI passes). Pass `--export-kicad <DIR>` to write routed KiCad fixture solutions to `<DIR>/<engine>/<fixture>.kicad_pcb` (with sibling `.kicad_pro` files copied alongside); add `--export-kicad-fills` to serialize `PourPipeline`'s filled copper zone polygons directly into the exported `.kicad_pcb` files instead of stripping fills for KiCad refill.

### Interactive Desktop Viewer (`pcb-ui`)

`crates/pcb-ui` is an excluded crate built with `gpui-kit` (`"PCB Router Viewer"`) providing a native macOS GPU-accelerated PCB viewer and live scrubbable routing timeline.

Launch it in release mode from the repository root:

```bash
cargo run --release --manifest-path crates/pcb-ui/Cargo.toml
# Or open a local .kicad_pcb file directly (auto-loads sibling .kicad_pro)
cargo run --release --manifest-path crates/pcb-ui/Cargo.toml -- path/to/board.kicad_pcb
```

To load fixtures from a custom directory containing a `manifest.json`, set `PCB_FIXTURES_DIR`:

```bash
PCB_FIXTURES_DIR=/path/to/fixtures cargo run --release --manifest-path crates/pcb-ui/Cargo.toml
```

- **Fixtures & Engine Modes (Top Toolbar):** Starts on `sample_breakout` (or the first fixture alphabetically, or an optional CLI `.kicad_pcb` path) in read-only **KiCad Reference** mode. Use the fixture dropdown or `Cmd+O` (`OpenBoard`) file picker to switch boards, or switch to **GridRouter** / **ShapeRouter** (both wrapped in `PourPipeline`) to start a live background routing run. Click **Run** / **Stop** to restart or cooperatively cancel an in-flight run, and **Fit (F)** to frame the full board.
- **Viewport Navigation (Center Canvas):** Drag with the primary mouse button (or two-finger swipe on a trackpad) to pan; pinch on a trackpad, scroll with a mouse wheel, or hold `Cmd`/`Ctrl`/`Alt` while swiping to zoom around the cursor.
- **Layers & Overlays (Left Sidebar):** Toggle individual copper layers (`F.Cu`, inner layers, `B.Cu`, colored with `pcb_core::layer_color`) and structural overlays (`Outline / Cutouts`, `Pads`, `Vias`, `Keepouts`, `Copper Pours`) independently.
- **Timeline Scrubbing (Bottom Bar):** In `GridRouter` and `ShapeRouter` modes, watch routing progress live or drag the slider / click `<` and `>` to inspect earlier PathFinder iterations, rip-ups, `post_opt`, and copper pour stages. Dragging to the live edge or clicking **Live** re-attaches to follow incoming events.
- **Keyboard Shortcuts:**
  - `Cmd+O` — Open a local `.kicad_pcb` file (`OpenBoard`)
  - `F` — Fit board to viewport
  - `Left` / `Right` — Step backward / forward one timeline event
  - `1`–`9` — Toggle copper layers 1–9
  - `Cmd+Q` — Cancel any active run and quit cleanly

### Interactive Terminal Workbench (`pcb-tui`)

`crates/pcb-tui` is an excluded crate built with `tgk` and pure-Rust CPU `vello_cpu` rendering (zero GPU/Mesa/Vulkan prerequisites) providing a full-screen interactive PCB viewer and live scrubbable routing workbench on macOS and Linux terminals supporting the Kitty Terminal Graphics Protocol (Kitty, Ghostty, iTerm2, SSH, and `tmux` with `allow-passthrough on`).

Run directly from source or install onto `$PATH`:

```bash
# Default repo fixture (sample_breakout)
cargo run --release --manifest-path crates/pcb-tui/Cargo.toml

# Open any local .kicad_pcb (auto-loads sibling .kicad_pro)
cargo run --release --manifest-path crates/pcb-tui/Cargo.toml -- path/to/board.kicad_pcb

# Check Kitty TGP / tmux passthrough readiness (exit 0 if ready, 3 otherwise)
cargo run --release --manifest-path crates/pcb-tui/Cargo.toml -- --check-terminal

# Optional local install
cargo install --locked --path crates/pcb-tui
pcb-tui --fixtures-dir /path/to/fixtures   # or set PCB_FIXTURES_DIR
```

- **Keymap:** `h`/`j`/`k`/`l` pan, `+`/`=`/`-` zoom, `f`/`0` Fit, `1`–`9` copper layers, `O`/`P`/`V`/`K`/`C` overlays, `b` sidebar, `z` zen mode, `o` Fixture Picker, `m`/`M` cycle engine mode, `r`/`x` Run/Stop, `Left`/`Right` (`±1`) and `[`/`]` (`±10`) scrub, `Home`/`End` first/live, `Space` Live/Pinned, `?` Help, `Esc` dismiss, `Ctrl+C` two-stage stop-then-quit, `q`/`Ctrl+Q` quit. See [`crates/pcb-tui/README.md`](./crates/pcb-tui/README.md) for full details.

### Interactive Web Viewer (`crates/pcb-wasm`, `web/`, & `./viewer/`)

`web/` is a self-contained Svelte 5 + TypeScript + Vite 8 + WebGL2 browser viewer backed by the excluded `crates/pcb-wasm` Web Worker bridge (`wasm-bindgen` + `earcutr` + `serde`/`serde_json` + `pcb-workbench` with `default-features = false`). It runs `GridRouter` and `ShapeRouter` (wrapped in `PourPipeline`) directly in the browser over bundled KiCad fixtures with pan/zoom, layer toggles, and live timeline scrubbing.

Run locally (requires Node.js 22+, `pnpm`, `rustup target add wasm32-unknown-unknown`, and `wasm-bindgen-cli` matching `crates/pcb-wasm/Cargo.lock`):

```bash
pnpm --dir web install --frozen-lockfile
pnpm --dir web run dev
```

Verify `pcb-wasm` and `web/` locally (mirroring [`.github/workflows/web.yml`](.github/workflows/web.yml)):

```bash
python3 scripts/check_manifest_drift.py
cargo test --manifest-path crates/pcb-wasm/Cargo.toml -- --nocapture
cargo deny --manifest-path crates/pcb-wasm/Cargo.toml check licenses
pnpm --dir web run build
pnpm --dir web run check && pnpm --dir web run lint && pnpm --dir web run format:check && pnpm --dir web run licenses && pnpm --dir web run test && pnpm --dir web run test:contract
```

On GitHub Pages, the production web bundle is mounted at `./viewer/` (`https://domesticmouse.github.io/pcb-router-rs/viewer/`) alongside the evidence dashboard, which deep-links directly to `./viewer/` in the header and `./viewer/?fixture=<id>&mode=<reference|grid|shape>` on each KiCad fixture row.

### Adding KiCad `.kicad_pcb` Fixtures

Drop routed KiCad 6–10 `.kicad_pcb` files (and optional sibling `.kicad_pro` files) into [`fixtures/kicad/`](fixtures/kicad/README.md). They are automatically discovered by both `cargo test` and `pcb-bench`, which evaluate your existing routing as a `kicad-reference` baseline and compare every router on pass/fail, wirelength (`mm` / `%`), via delta, DRC count, solve time, and side-by-side SVGs.

On every push to `main`, [`.github/workflows/pages.yml`](.github/workflows/pages.yml) runs `cargo fmt --check`, `cargo test`, and `cargo clippy` (`test`), generates the evidence site with `pcb-bench --strict` (`evidence`), builds the `pcb-wasm` + `web/` bundle mounted at `./viewer/` (`build-web`), and publishes the combined site to GitHub Pages (`https://domesticmouse.github.io/pcb-router-rs/`). Pull requests touching workspace Rust crates, fixtures, or the workflow run `test` (gated by `rust-ci`) in parallel with `evidence` (uploading `routing-evidence-site` as a workflow artifact), while docs-only PRs skip the Rust build.

### Mutation Testing

[`.cargo/mutants.toml`](.cargo/mutants.toml) configures [`cargo-mutants`](https://mutants.rs/) for the seven core logic crates (`pcb-core`, `pcb-trace`, `pcb-drc`, `pcb-io`, `pcb-pour`, `pcb-router-grid`, and `pcb-router-shape`), skipping the disk-heavy 10-fixture KiCad tests, zero-drift round-trip sweep, and redundant suite wrappers (7 skipped tests in `additional_cargo_test_args`) while keeping all unit tests, doc-tests, and canonical/poured scenarios active.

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

Enable the repository's pre-commit formatting hook (`cargo fmt --all -- --check` plus excluded crates `crates/pcb-ui`, `crates/pcb-tui`, and `crates/pcb-wasm`) once per clone:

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
