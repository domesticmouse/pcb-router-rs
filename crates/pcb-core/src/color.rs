//! Canonical KiCad-inspired copper stackup layer color palette.

use crate::{Board, LayerId};

/// Default color for the top copper layer (`F.Cu`, stackup index `0`).
pub const LAYER_COLOR_TOP: &str = "#ef4444";
/// Default color for the bottom copper layer (`B.Cu`, last stackup index on `>= 2` layers).
pub const LAYER_COLOR_BOTTOM: &str = "#3b82f6";
/// Repeating KiCad-inspired palette for inner copper layers (`In1.Cu`, `In2.Cu`, ...).
pub const LAYER_COLOR_INNER: [&str; 4] = ["#eab308", "#a855f7", "#14b8a6", "#ec4899"];
/// Fallback color for layers not present in the board stackup.
pub const LAYER_COLOR_UNKNOWN: &str = "#94a3b8";

/// Return the KiCad-inspired color for a copper layer at stackup `index` out of `count` layers.
///
/// - Top layer (`index == 0`): [`LAYER_COLOR_TOP`] (red)
/// - Bottom layer (`count >= 2 && index == count - 1`): [`LAYER_COLOR_BOTTOM`] (blue)
/// - Inner layers (`1..count - 1`): cycles through [`LAYER_COLOR_INNER`] (amber, purple, teal, pink)
/// - Out-of-range (`count == 0 || index >= count`): [`LAYER_COLOR_UNKNOWN`]
pub fn stackup_layer_color(index: usize, count: usize) -> &'static str {
    if count == 0 || index >= count {
        LAYER_COLOR_UNKNOWN
    } else if index == 0 {
        LAYER_COLOR_TOP
    } else if count >= 2 && index == count - 1 {
        LAYER_COLOR_BOTTOM
    } else {
        LAYER_COLOR_INNER[(index - 1) % LAYER_COLOR_INNER.len()]
    }
}

/// Return the stackup-aware KiCad-inspired color for `layer` on `board`.
///
/// Falls back to [`LAYER_COLOR_UNKNOWN`] when `layer` is not part of `board.layers`.
pub fn layer_color(board: &Board, layer: LayerId) -> &'static str {
    match board.layers.iter().position(|l| l.id == layer) {
        Some(idx) => stackup_layer_color(idx, board.layers.len()),
        None => LAYER_COLOR_UNKNOWN,
    }
}

#[cfg(test)]
mod tests {
    use crate::{Board, LayerId, Rect};

    use super::*;

    #[test]
    fn stackup_layer_colors_distinguish_single_two_four_and_seven_layer_boards() {
        let outline = Rect::from_mm(0.0, 0.0, 20.0, 10.0);

        // 1-layer board: top only, out-of-range falls back to unknown.
        assert_eq!(stackup_layer_color(0, 1), LAYER_COLOR_TOP);
        assert_eq!(stackup_layer_color(1, 1), LAYER_COLOR_UNKNOWN);
        assert_eq!(stackup_layer_color(0, 0), LAYER_COLOR_UNKNOWN);

        // 2-layer board: F.Cu red, B.Cu blue.
        let two = Board::builder("two", outline).layers(2).build();
        assert_eq!(layer_color(&two, LayerId(0)), "#ef4444");
        assert_eq!(layer_color(&two, LayerId(1)), "#3b82f6");
        assert_eq!(layer_color(&two, LayerId(9)), "#94a3b8");

        // 4-layer board: F.Cu red, In1 amber, In2 purple, B.Cu blue.
        let four = Board::builder("four", outline).layers(4).build();
        assert_eq!(layer_color(&four, LayerId(0)), "#ef4444");
        assert_eq!(layer_color(&four, LayerId(1)), "#eab308");
        assert_eq!(layer_color(&four, LayerId(2)), "#a855f7");
        assert_eq!(layer_color(&four, LayerId(3)), "#3b82f6");

        // 7-layer board: inner layers cycle amber, purple, teal, pink, amber; bottom blue.
        assert_eq!(stackup_layer_color(1, 7), "#eab308");
        assert_eq!(stackup_layer_color(2, 7), "#a855f7");
        assert_eq!(stackup_layer_color(3, 7), "#14b8a6");
        assert_eq!(stackup_layer_color(4, 7), "#ec4899");
        assert_eq!(stackup_layer_color(5, 7), "#eab308");
        assert_eq!(stackup_layer_color(6, 7), "#3b82f6");
    }
}
