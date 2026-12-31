# `pcb-tui-proto` — THROWAWAY PROTOTYPE (Ticket #358 / Map #345)

Throwaway head-to-head CPU `RGBA8` PCB renderer prototype comparing:
1. **`TileSdfRenderer`**: purpose-built `64×64`-tile analytic-SDF + even-odd scanline rasterizer (`rayon`, `4 KiB` L1 tile `u8` coverage buffer, zero `earcutr`, `#![forbid(unsafe_code)]`).
2. **`VelloCpuRenderer`**: `vello_cpu 0.5.0` (`default-features = false, features = ["std", "u8_pipeline", "multithreading"]`, zero-copy `PixmapMut` into `tgk::FrameBuffer`, native `push_opacity_layer` + `Fill::EvenOdd`, zero `earcutr`, `#![forbid(unsafe_code)]`).

Both adapters implement the exact 5-method imperative `BoardRenderer` seam defined in ticket #348 and produce leased `tgk::FrameHandle` buffers (`PixelFormat::Rgba8`, `AlphaMode::Premultiplied`).

**Not for production / never merged to `main`.** Lives on throwaway branch `prototype/tui-cpu-renderer-bench` as a primary source.

## Run

```bash
# Run both renderers on combined_unit (1920x1080 and 2560x1440) and dump 6-stage parity PNGs:
cargo run --release --manifest-path crates/pcb-tui-proto/Cargo.toml -- --dump-pngs /tmp/pcb-tui-parity

# Run an individual renderer for isolated Peak RSS measurement:
/usr/bin/time -l cargo run --release --manifest-path crates/pcb-tui-proto/Cargo.toml --no-default-features -- --renderer tile-sdf
/usr/bin/time -l cargo run --release --manifest-path crates/pcb-tui-proto/Cargo.toml -- --renderer vello-cpu
```
