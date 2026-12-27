# `pcb-svg` Source (`crates/pcb-svg/src`)

## Overview
Standalone SVG renderer for `pcb_core::Board` layouts, optional `pcb_core::RoutingSolution` copper geometry, optional `pcb_drc::DrcReport` violation/ratsnest overlays, and optional `pcb_core::DebugOverlay` primitives. Produces self-contained XML/SVG strings with deterministic layer z-ordering and stackup color mapping.

## Interface
- `[lib.rs:render_svg]`: `pub fn render_svg(board: &Board, solution: Option<&RoutingSolution>, drc: Option<&DrcReport>, debug: Option<&DebugOverlay>, options: &SvgOptions) -> String` — renders a board and optional overlays to a standalone SVG document.
- `[lib.rs:SvgOptions]`: `pub struct` configuring `px_per_mm` (default `24.0`), `max_board_px` (default `Some(1200.0)`), `margin_mm` (default `2.0`), `show_grid` (default `true`), `pad_labels: PadLabelMode`, and `title: Option<String>`.
- `[lib.rs:PadLabelMode]`: `pub enum` (`Auto { max_pads: usize }` default `64`, `Always`, `Never`) controlling pad label rendering.
- `[lib.rs:stackup_layer_color]`: `pub fn stackup_layer_color(index: usize, count: usize) -> &'static str` — maps stackup layer index/count to canonical hex color.
- `[lib.rs:layer_color]`: `pub fn layer_color(board: &Board, layer: LayerId) -> &'static str` — resolves a `LayerId` against `board.layers` using `stackup_layer_color`.
- `[lib.rs:LAYER_COLOR_TOP]` (`"#ef4444"`), `[lib.rs:LAYER_COLOR_BOTTOM]` (`"#3b82f6"`), `[lib.rs:LAYER_COLOR_INNER]` (`["#eab308", "#a855f7", "#14b8a6", "#ec4899"]`), `[lib.rs:LAYER_COLOR_UNKNOWN]` (`"#94a3b8"`): `pub const` stackup palette constants.

## Invariants
- `[lib.rs:stackup_layer_color]` / `[lib.rs:layer_color]`: Returns `LAYER_COLOR_UNKNOWN` when `count == 0`, `index >= count`, or `layer` is absent from `board.layers`; maps `index == 0` to `LAYER_COLOR_TOP`, `count >= 2 && index == count - 1` to `LAYER_COLOR_BOTTOM`, and cycles `LAYER_COLOR_INNER[(index - 1) % 4]` for inner layers.
- `[lib.rs:render_svg]`: Clamps board dimensions in mm to `>= 1.0` and viewport width to `>= 420.0`; caps scale to `options.px_per_mm.min(cap / max_span)` when `options.max_board_px` is `Some(cap)` with `cap > 0.0`.
- `[lib.rs:render_svg]`: Converts mathematical `+Y`-up board coordinates to SVG `+Y`-down coordinates below a `34.0px` header banner, and negates pad rotation (`-pad.rotation_deg()`) when `pad.rotation_mdeg % 360_000 != 0`.
- `[lib.rs:render_svg]`: Coarsens reference grid step by max board span (`> 80mm -> 10mm`, `> 35mm -> 5mm`, else `1mm`) and clips grid lines to `#board-substrate-clip` when `board.outline_polygon` is `Some`.
- `[lib.rs:render_svg]`: Enforces fixed z-order: background -> header -> board substrate/grid/cutouts -> debug overlays -> keepouts -> filled copper zones (bottom-to-top) -> tracks (bottom-to-top) -> pads -> vias -> ratsnest -> DRC warnings -> DRC errors.
- `[lib.rs:append_ring_path]` / `[lib.rs:render_svg]`: Skips polygon rings with `< 3` vertices, renders filled polygons with `fill-rule="evenodd"`, flags tracks narrower than `board.effective_trace_width(track.net)` with `data-neckdown="true"`, clamps rendered track stroke width to `>= 1.0px`, and classifies vias via `pcb_drc::classify_stitching_vias(board, sol)` (`data-via-kind="stitching"` or `"signal"`).
- `[lib.rs:escape_xml]`: Escapes `&`, `<`, `>`, `"`, and `'` for all interpolated titles, names, labels, colors, and DRC messages.

## Side Effects
- None

## Verification
- Run: `cargo test -p pcb-svg`
