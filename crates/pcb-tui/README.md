# pcb-tui

## Overview

Interactive full-screen terminal PCB viewer and live scrubbable routing workbench built with [`tgk`](https://github.com/terminal-graphics/tgk) and pure-Rust CPU [`vello_cpu`](https://crates.io/crates/vello_cpu) (`0.5.0`) rendering, targeting macOS and Linux terminals with Kitty Terminal Graphics Protocol (TGP) support locally, over SSH, and inside `tmux` (`allow-passthrough on`) with zero GPU/Mesa/Vulkan/EGL prerequisites ([`Cargo.toml`](./Cargo.toml)).

`crates/pcb-tui` is listed under `[workspace] exclude` in root [`Cargo.toml`](../../Cargo.toml) with its own committed [`Cargo.lock`](./Cargo.lock) and Unix-scoped [`deny.toml`](./deny.toml) (zero license exceptions, `unsafe_code = "forbid"`). It is verified on both `ubuntu-latest` and `macos-latest` by [`.github/workflows/tui.yml`](../../.github/workflows/tui.yml).

## Running & Installing

```bash
# Run from the repository root (defaults to sample_breakout in KiCad Reference mode)
cargo run --release --manifest-path crates/pcb-tui/Cargo.toml

# Open any local KiCad board (auto-loads sibling .kicad_pro when present)
cargo run --release --manifest-path crates/pcb-tui/Cargo.toml -- path/to/board.kicad_pcb

# Boot directly into GridRouter or ShapeRouter live routing on a named fixture
cargo run --release --manifest-path crates/pcb-tui/Cargo.toml -- -f kick_drum -m grid

# List available repository fixtures without entering alt-screen
cargo run --release --manifest-path crates/pcb-tui/Cargo.toml -- --list-fixtures

# Check terminal Kitty TGP / tmux passthrough readiness (exit 0 if ready, 3 otherwise)
cargo run --release --manifest-path crates/pcb-tui/Cargo.toml -- --check-terminal

# Optional local install onto $PATH
cargo install --locked --path crates/pcb-tui
pcb-tui path/to/board.kicad_pcb
```

When running outside the repository without a positional `[BOARD]`, pass `--fixtures-dir <DIR>` or set `PCB_FIXTURES_DIR=/path/to/fixtures`. Inside `tmux`, enable passthrough with `tmux set -g allow-passthrough on`.

## Keymap & Mouse Controls

### Canvas & View
- `h` / `j` / `k` / `l` — Pan board (`15%` of canvas)
- `+` / `=` / `-` — Zoom in / out (`1.25×` around canvas center)
- `f` / `0` — Fit board to viewport
- `1`–`9` — Toggle copper layers 1–9
- `O` / `P` / `V` / `K` / `C` — Toggle overlays (Outline/Cutouts, Pads, Vias, Keepouts, Copper Pours)
- `b` — Toggle left layer & overlay sidebar (auto-collapses below `100` cols; opens as drawer when narrow)
- `z` — Toggle zen mode (100% board canvas)
- **Mouse:** Left/middle drag to pan, scroll wheel to zoom around cursor (or scroll sidebar layers), double-click canvas to Fit

### Workbench, Routing, & Timeline
- `o` — Open searchable Fixture Picker (pins `(local) <filename>` when launched with a local `.kicad_pcb`)
- `m` / `M` — Cycle engine mode (`KiCad Reference` / `GridRouter` / `ShapeRouter`) forward / backward
- `r` / `x` — Run / restart or cooperatively stop background routing
- `Left` / `Right` — Step timeline backward / forward 1 frame
- `[` / `]` or `Shift+Left` / `Shift+Right` — Step timeline backward / forward 10 frames
- `Home` / `End` — Jump to first frame / live head
- `Space` — Toggle `FollowLive` / `Pinned`
- **Mouse:** Click toolbar controls, sidebar toggles, `[<]`/`[>]`, `[Live]`, or click/drag the timeline scrubber track
- `?` / `Esc` — Open Help cheatsheet / close modal or dismiss error banner
- `Ctrl+C` — Two-stage stop-then-quit (stops an active run on first press; quits when idle or pressed again while stopping)
- `q` / `Ctrl+Q` — Immediate clean quit (`Ctrl+Z` suspends/resumes; `F12` toggles `tgk` performance HUD)

## Architecture

- [`src/lib.rs`](src/lib.rs): Library root exporting `app`, `cli`, `diagnostics`, `renderer`, `session`, and `workbench` for integration tests.
- [`src/cli.rs`](src/cli.rs): Flat `clap` v4 CLI parser (`[BOARD]` vs. `-f`/`--fixture` mutual exclusion, `--fixtures-dir`/`PCB_FIXTURES_DIR`, `-m`/`--mode` with `web/`/`pcb-bench` aliases, `--list-fixtures`, `--check-terminal`).
- [`src/diagnostics.rs`](src/diagnostics.rs): Plain-text `--check-terminal` capability report, non-garbling remediation messages (`NotATerminal`, `NoPassthrough`, `NoGraphics`, `NoCellSize`, `NoRoom`), and exit codes (`0`/`1`/`2`/`3`).
- [`src/renderer.rs`](src/renderer.rs): Concrete 5-method CPU `BoardRenderer` (`vello_cpu 0.5.0`, `u8_pipeline`, `multithreading`) with 6-stage `pcb-ui` / ADR-0017 parity, native `Fill::EvenOdd` Filled Copper Zones, `pour_revision` caching, `tgk::FramePool` leasing, and two-state `damage_mut()`.
- [`src/workbench.rs`](src/workbench.rs): Headless `WorkbenchState`, responsive 4-region opaque-band `Layout` (`40×10` min-size guard), `HitMap`, `ActiveDrag`, `OSC 22` pointer shapes, Fixture Picker & Help modals, and conflict-free input handling.
- [`src/session.rs`](src/session.rs): Thin TUI adapter over `pcb_workbench::session::RoutingSession` mapping `tgk::ImageMode` to transport-aware polling (`None` idle, `16 ms` local `FollowLive`, `100 ms` `Inline`/SSH `FollowLive`, `250 ms` `Pinned`/`Stopping`).
- [`src/app.rs`](src/app.rs) & [`src/main.rs`](src/main.rs): Thin `tgk` pull-loop adapter wiring `pcb_workbench::platform::RunController`, `pcb_workbench::platform::BoardLoader`, `pcb_workbench::reference_snapshot`, `Event::Redraw` (`DEC 2026` sync frames), standalone `TextLayer` chrome flushes, and clean shutdown (`cancel_active()` → `app.close()` → `shutdown(200 ms)`).
- `tests/` - End-to-end PTY integration tests ([`tests/pty_diagnostics.rs`](tests/pty_diagnostics.rs), [`tests/pty_static.rs`](tests/pty_static.rs), [`tests/pty_live_and_remote.rs`](tests/pty_live_and_remote.rs)).

## Verification

```bash
cargo fmt --manifest-path crates/pcb-tui/Cargo.toml -- --check
cargo deny --locked --manifest-path crates/pcb-tui/Cargo.toml check licenses
cargo clippy --locked --manifest-path crates/pcb-tui/Cargo.toml --all-targets -- -D warnings
cargo test --locked --manifest-path crates/pcb-tui/Cargo.toml -- --nocapture
```
