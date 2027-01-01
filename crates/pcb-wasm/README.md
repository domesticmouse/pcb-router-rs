# `pcb-wasm`

## Overview

WebAssembly (`wasm-bindgen`) Web Worker bridge crate for the browser WebGL2 PCB viewer in [`web/`](../../web/). Parses KiCad `.kicad_pcb` / `.kicad_pro` boards in-memory, delegates `PourPipeline` routing over `GridRouter` or `ShapeRouter` via `pcb-workbench` (`default-features = false`), triangulates polygons with `earcutr`, and encodes WebGL2 SDF/mesh buffers alongside borrowed `serde`/`serde_json` wire metadata DTOs for zero-copy `postMessage` transfer.

`crates/pcb-wasm` is listed under `[workspace] exclude` in root [`../../Cargo.toml`](../../Cargo.toml) (ADR-0013) with its own committed [`Cargo.lock`](./Cargo.lock) and SPDX license allowlist [`deny.toml`](./deny.toml) so `wasm-bindgen` and `js-sys` never enter the root lockfile or relax `unsafe_code = "forbid"` on core workspace crates. It links `pcb-workbench` with `default-features = false` (pulling `pcb-pour` with `default-features = false`, serial mode, no `rayon`), sets `[lints.rust] unsafe_code = "deny"` at crate level, and enforces `#![forbid(unsafe_code)]` on every internal module with zero hand-written `unsafe`.

It is verified on `ubuntu-latest` by [`.github/workflows/web.yml`](../../.github/workflows/web.yml) and packaged for GitHub Pages by [`.github/actions/build-web/action.yml`](../../.github/actions/build-web/action.yml).

## Subdirectories & Boundaries

- [`Cargo.toml`](./Cargo.toml) - Standalone crate manifest (`crate-type = ["cdylib", "rlib"]`, `wasm-bindgen = "0.2.130"`, `js-sys = "0.3"`, `earcutr = "0.4"`, `serde`, `serde_json`, `pcb-workbench` with `default-features = false`).
- [`Cargo.lock`](./Cargo.lock) - Committed standalone lockfile pinning `wasm-bindgen` and transitive WASM dependencies (read by [`.github/actions/build-web/action.yml`](../../.github/actions/build-web/action.yml) to pin `wasm-bindgen-cli`).
- [`deny.toml`](./deny.toml) - ADR-0013 permissive Apache-2.0-compatible SPDX license allowlist enforced by `cargo deny`.
- [`src`](./src/README.md) - `#[wasm_bindgen]` FFI handles (`lib.rs`), WebGL2 SDF/mesh + `serde_json` wire DTO encoder (`encode.rs`), panic-formatting runtime helpers (`runtime.rs`), stateful worker session and throttled progress observer (`session.rs`), and `earcutr` polygon triangulation (`triangulate.rs`).

## Building & Verification

```bash
cargo fmt --manifest-path crates/pcb-wasm/Cargo.toml -- --check
cargo clippy --manifest-path crates/pcb-wasm/Cargo.toml --all-targets -- -D warnings
cargo clippy --manifest-path crates/pcb-wasm/Cargo.toml --target wasm32-unknown-unknown -- -D warnings
cargo test --manifest-path crates/pcb-wasm/Cargo.toml -- --nocapture
cargo deny --manifest-path crates/pcb-wasm/Cargo.toml check licenses
pnpm --dir web run wasm:release
```
