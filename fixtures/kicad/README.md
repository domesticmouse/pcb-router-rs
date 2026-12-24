# KiCad `.kicad_pcb` Test Fixtures

Drop any routed KiCad 6–10 `.kicad_pcb` files into this directory (along with optional sibling `.kicad_pro` files for exact design rules and netclasses).

Every `*.kicad_pcb` file placed here is **automatically discovered** by both `cargo test` and `pcb-bench`:

- The file's existing tracks, arcs, vias, and **Filled Copper Zones** are evaluated through `pcb-drc` as a **`kicad-reference`** baseline.
- Every routing engine routes the unrouted board from scratch and is compared against your existing routing on:
  - **Pass / Fail** (100% electrical connectivity + 0 DRC violations)
  - **Quality deltas vs reference**: total wirelength (`mm` & `%`), via count (`±delta`), track count, and DRC violations
  - **Performance & memory telemetry**: solve time (`ms`), router DRC time (`ms`), reference DRC time (`ms`), PathFinder iterations, and estimated heap usage (when reported by the engine)
  - **Side-by-side SVG visuals** (`kicad-reference` next to each router)

## Commands

```bash
# Run all tests including KiCad fixture comparisons (prints full comparison table)
cargo test --workspace -- --nocapture

# Require every KiCad fixture to pass DRC (ignores expect_pass: false)
PCB_FIXTURE_STRICT=1 cargo test -p pcb-router-grid -- --nocapture

# Build the static comparison dashboard (HTML + side-by-side SVGs + metrics.json)
cargo run --release -p pcb-bench -- --out target/pcb-pages

# Fast repeatable release benchmark on large fixtures (skips canonical scenarios & SVG rendering)
cargo run --release -p pcb-bench -- --no-scenarios --no-svg --fixture combined_unit --fixture drum_sequencer

# Point to an alternate fixtures directory
cargo run --release -p pcb-bench -- --fixtures /path/to/boards --out target/pcb-pages
```

## Optional `manifest.json`

By default, newly added `.kicad_pcb` files run with `expect_pass: false`, so real-world boards that are still too hard for a router report `XFAIL` (with full metrics and SVGs) without breaking CI.

Use `manifest.json` to configure per-fixture expectations, design rule overrides (when no `.kicad_pro` is present), ignored nets, or quality/time budgets keyed by filename stem:

```json
{
  "defaults": {
    "expect_pass": false
  },
  "fixtures": {
    "my_board": {
      "description": "4-layer MCU breakout",
      "expect_pass": true,
      "max_wirelength_ratio": 1.25,
      "max_via_delta": 4,
      "max_elapsed_ms": 2000.0,
      "ignore_nets": [],
      "rules": {
        "trace_width_mm": 0.15,
        "clearance_mm": 0.15,
        "via_diameter_mm": 0.45,
        "via_drill_mm": 0.20,
        "edge_clearance_mm": 0.30,
        "allow_via_in_pad": false,
        "allow_blind_buried_vias": false
      }
    }
  }
}
```

### Why `max_elapsed_ms` Is Left Unset in `manifest.json`

`max_elapsed_ms` is intentionally left **unset** in this repository's `fixtures/kicad/manifest.json` (while remaining supported in the schema as an opt-in local budget):

- Wall-clock timings vary across shared CI runners and debug vs `--release` builds, so hard wall-clock gates in `cargo test` cause flaky failures.
- Instead, wall-clock solve and DRC timings are kept purely informational in `pcb-bench` stdout, `metrics.json`, and the GitHub Pages dashboard, while deterministic structural and algorithmic tests guard performance and memory regressions in CI.
- For repeatable before/after timing and memory measurements on large fixtures, run the `--release` `pcb-bench` command above:

```bash
cargo run --release -p pcb-bench -- --no-scenarios --no-svg --fixture combined_unit --fixture drum_sequencer
```

### Status Labels

| Status | Meaning | Breaks `cargo test`? |
| :--- | :--- | :--- |
| `PASS` | Clean DRC + meets budgets (`expect_pass: true`) | No |
| `UPASS` | Clean DRC while `expect_pass: false` (ready to promote to `true`) | No |
| `XFAIL` | Failed DRC while `expect_pass: false` (tracked without blocking CI) | No |
| `FAIL` | Failed DRC or budget while `expect_pass: true` (or `PCB_FIXTURE_STRICT=1`) | Yes |
