# `pcb-svg` Source (`crates/pcb-svg/src`)

## Overview
Standalone SVG renderer for `pcb_core::Board` layouts, optional `pcb_core::RoutingSolution` copper geometry, optional `pcb_drc::DrcReport` violation/ratsnest overlays, and optional `pcb_core::DebugOverlay` primitives. Produces self-contained XML/SVG strings with deterministic layer z-ordering and stackup color mapping (re-exported from [`../../pcb-core/src/color.rs`](../../pcb-core/src/color.rs)).

## Interface
- [`lib.rs:render_svg`](./lib.rs): `pub fn render_svg(board: &Board, solution: Option<&RoutingSolution>, drc: Option<&DrcReport>, debug: Option<&DebugOverlay>, options: &SvgOptions) -> String` — renders a board and optional overlays to a standalone SVG document.
- [`lib.rs:SvgOptions`](./lib.rs): `pub struct` configuring `px_per_mm` (default `24.0`), `max_board_px` (default `Some(1200.0)`), `margin_mm` (default `2.0`), `show_grid` (default `true`), `pad_labels: PadLabelMode`, and `title: Option<String>`.
- [`lib.rs:PadLabelMode`](./lib.rs): `pub enum` (`Auto { max_pads: usize }` default `64`, `Always`, `Never`) controlling pad label rendering.
- [`lib.rs:pub use pcb_core::{...}`](./lib.rs): Re-exports `stackup_layer_color`, `layer_color`, `LAYER_COLOR_TOP` (`"#ef4444"`), `LAYER_COLOR_BOTTOM` (`"#3b82f6"`), `LAYER_COLOR_INNER` (`["#eab308", "#a855f7", "#14b8a6", "#ec4899"]`), and `LAYER_COLOR_UNKNOWN` (`"#94a3b8"`) whose canonical definitions live in [`../../pcb-core/src/color.rs`](../../pcb-core/src/color.rs).
- [`tests.rs`](./tests.rs): `#[cfg(test)]` unit-test suite covering SVG rendering, layer z-order, header layout, filled polygons, neckdown tags, and XML escaping.

## Invariants
- [`lib.rs:pub use pcb_core::{stackup_layer_color, layer_color}`](./lib.rs): Color lookup invariants are owned by [`../../pcb-core/src/color.rs`](../../pcb-core/src/color.rs) (`LAYER_COLOR_UNKNOWN` when `count == 0`, `index >= count`, or `layer` is absent from `board.layers`; `index == 0` -> `LAYER_COLOR_TOP`; `count >= 2 && index == count - 1` -> `LAYER_COLOR_BOTTOM`; inner layers cycle `LAYER_COLOR_INNER[(index - 1) % 4]`).
- [`lib.rs:render_svg`](./lib.rs): Clamps board dimensions in mm to `>= 1.0` and viewport width to `>= 420.0`; caps scale to `options.px_per_mm.min(cap / max_span)` when `options.max_board_px` is `Some(cap)` with `cap > 0.0`.
- [`lib.rs:render_svg`](./lib.rs): Converts mathematical `+Y`-up board coordinates to SVG `+Y`-down coordinates below a header banner (`34.0px` single-row by default, switching automatically to a `52.0px` two-row stacked header with title on row 1 and left-aligned status badge on row 2 whenever estimated combined text width exceeds `svg_w - 32.0`), and negates pad rotation (`-pad.rotation_deg()`) when `pad.rotation_mdeg % 360_000 != 0`.
- [`lib.rs:render_svg`](./lib.rs): Coarsens reference grid step by max board span (`> 80mm -> 10mm`, `> 35mm -> 5mm`, else `1mm`) and clips grid lines to `#board-substrate-clip` when `board.outline_polygon` is `Some`.
- [`lib.rs:render_svg`](./lib.rs): Enforces fixed z-order: background -> header -> board substrate/grid/cutouts -> debug overlays -> keepouts -> per-layer copper bottom-to-top (`zones-{layer}` -> `tracks-{layer}` -> `pads-{layer}` for `LayerSet::Single` and `LayerSet::Some` pads in that layer's color) -> `pads-tht` (`LayerSet::All` annular rings) -> `pad-drills` -> `pad-labels` -> vias -> ratsnest -> DRC warnings -> DRC errors.
- [`lib.rs:append_ring_path`](./lib.rs) / [`lib.rs:render_svg`](./lib.rs): Skips polygon rings with `< 3` vertices, renders filled polygons with `fill-rule="evenodd"`, flags tracks narrower than `board.effective_trace_width(track.net)` with `data-neckdown="true"`, clamps rendered track stroke width to `>= 1.0px`, and classifies vias via `pcb_drc::classify_stitching_vias(board, sol)` (`data-via-kind="stitching"` or `"signal"`).
- [`lib.rs:escape_xml`](./lib.rs): Escapes `&`, `<`, `>`, `"`, and `'` for all interpolated titles, names, labels, colors, and DRC messages.

## Side Effects
- None

## Verification
- Run: `cargo test -p pcb-svg`
