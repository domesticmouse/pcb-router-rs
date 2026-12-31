//! Shared dark-theme RGB/alpha palette and legibility clamping constants for PCB viewers.

use pcb_core::Nm;

use crate::state::RunStatus;

/// Canvas backdrop color (`#0f172a`), also used for board cutouts and drill holes.
pub const CANVAS_BACKDROP_RGB: u32 = 0x0f172a;
/// Board substrate fill color (`#0d2219`).
pub const BOARD_SUBSTRATE_RGB: u32 = 0x0d2219;
/// Board outline and cutout stroke color (`#facc15`).
pub const BOARD_OUTLINE_RGB: u32 = 0xfacc15;
/// Interior cutout fill color (`#0f172a`).
pub const CUTOUT_FILL_RGB: u32 = CANVAS_BACKDROP_RGB;
/// Pad and via drill hole fill color (`#0f172a`).
pub const DRILL_HOLE_RGB: u32 = CANVAS_BACKDROP_RGB;

/// Keepout region fill RGB (`#f97316`).
pub const KEEPOUT_FILL_RGB: u32 = 0xf97316;
/// Keepout region fill alpha (`0x38`).
pub const KEEPOUT_FILL_ALPHA: u8 = 0x38;
/// Keepout region stroke RGB (`#fb923c`).
pub const KEEPOUT_STROKE_RGB: u32 = 0xfb923c;

/// Multi-layer / through-hole pad copper RGB (`#d4a017`).
pub const MULTI_LAYER_PAD_RGB: u32 = 0xd4a017;
/// Pad fill alpha (`0xeb`).
pub const PAD_ALPHA: u8 = 0xeb;

/// Via outer annular ring RGB (`#e2e8f0`).
pub const VIA_OUTER_RGB: u32 = 0xe2e8f0;

/// Filled copper zone fill alpha (`0x40`).
pub const POUR_ALPHA: u8 = 0x40;
/// Copper track stroke alpha (`0xe6`).
pub const TRACK_ALPHA: u8 = 0xe6;

/// Fallback RGB (`#94a3b8`) used when a hex string fails to parse or a layer color is missing.
pub const FALLBACK_LAYER_RGB: u32 = 0x94a3b8;

/// Status dot RGB when routing is actively running (`#38bdf8`).
pub const STATUS_RUNNING_RGB: u32 = 0x38bdf8;
/// Status dot RGB when cancellation is in flight (`#fbbf24`).
pub const STATUS_STOPPING_RGB: u32 = 0xfbbf24;
/// Status dot RGB when routing finished cleanly (`#4ade80`).
pub const STATUS_FINISHED_RGB: u32 = 0x4ade80;
/// Status dot RGB when idle or cancelled (`#94a3b8`).
pub const STATUS_NEUTRAL_RGB: u32 = 0x94a3b8;
/// Status dot RGB when a run or board load failed (`#f87171`).
pub const STATUS_ERROR_RGB: u32 = 0xf87171;

/// Error banner background RGB (`#450a0a`).
pub const ERROR_BANNER_BG_RGB: u32 = 0x450a0a;
/// Error banner border RGB (`#991b1b`).
pub const ERROR_BANNER_BORDER_RGB: u32 = 0x991b1b;
/// Error banner foreground text RGB (`#fecaca`).
pub const ERROR_BANNER_TEXT_RGB: u32 = 0xfecaca;

/// Minimum screen-space radius (px) for copper circles (pads and via outer rings).
pub const MIN_COPPER_CIRCLE_RADIUS_PX: f32 = 0.75;
/// Minimum screen-space stroke width / rect side (px) for copper tracks and pads.
pub const MIN_COPPER_STROKE_PX: f32 = 1.0;
/// Minimum screen-space radius (px) below which drill holes are skipped rather than clamped up.
pub const MIN_DRILL_RADIUS_PX: f32 = 0.5;

/// Parse a `#rrggbb` hex string (such as `pcb_core::layer_color` output) into a `0xRRGGBB` `u32`.
pub fn parse_hex_rgb(hex: &str) -> u32 {
    let trimmed = hex.trim_start_matches('#');
    u32::from_str_radix(trimmed, 16).unwrap_or(FALLBACK_LAYER_RGB)
}

/// Map a [`RunStatus`] to its canonical dark-theme status dot RGB color.
pub const fn status_color_rgb(status: &RunStatus) -> u32 {
    match status {
        RunStatus::Running => STATUS_RUNNING_RGB,
        RunStatus::Stopping => STATUS_STOPPING_RGB,
        RunStatus::Finished => STATUS_FINISHED_RGB,
        RunStatus::Cancelled | RunStatus::Idle => STATUS_NEUTRAL_RGB,
        RunStatus::Error(_) => STATUS_ERROR_RGB,
    }
}

/// Compute the screen-space drill hole radius in pixels, returning `None` when `drill <= Nm(0)`
/// or when the projected radius is below [`MIN_DRILL_RADIUS_PX`].
pub fn drill_radius_px(drill: Nm, zoom_px_per_nm: f64) -> Option<f32> {
    if drill.0 <= 0 {
        return None;
    }
    let r = ((drill.0 as f64) * zoom_px_per_nm * 0.5) as f32;
    (r >= MIN_DRILL_RADIUS_PX).then_some(r)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_hex_rgb_parses_prefixed_bare_and_falls_back() {
        assert_eq!(parse_hex_rgb("#0f172a"), 0x0f172a);
        assert_eq!(parse_hex_rgb("facc15"), 0xfacc15);
        assert_eq!(parse_hex_rgb("#E2E8F0"), 0xe2e8f0);
        assert_eq!(parse_hex_rgb("not-hex"), FALLBACK_LAYER_RGB);
        assert_eq!(parse_hex_rgb(""), FALLBACK_LAYER_RGB);
    }

    #[test]
    fn status_color_rgb_maps_every_run_status() {
        assert_eq!(status_color_rgb(&RunStatus::Running), STATUS_RUNNING_RGB);
        assert_eq!(status_color_rgb(&RunStatus::Stopping), STATUS_STOPPING_RGB);
        assert_eq!(status_color_rgb(&RunStatus::Finished), STATUS_FINISHED_RGB);
        assert_eq!(status_color_rgb(&RunStatus::Cancelled), STATUS_NEUTRAL_RGB);
        assert_eq!(status_color_rgb(&RunStatus::Idle), STATUS_NEUTRAL_RGB);
        assert_eq!(
            status_color_rgb(&RunStatus::Error("err".into())),
            STATUS_ERROR_RGB
        );
    }

    #[test]
    fn drill_radius_px_guards_non_positive_and_skips_subpixel_drills() {
        assert_eq!(drill_radius_px(Nm(0), 1e-4), None);
        assert_eq!(drill_radius_px(Nm(-100_000), 1e-4), None);

        // Zoomed out: 0.3 mm drill at 2e-6 px/nm -> radius = 0.3 px < 0.5 px -> skipped.
        assert_eq!(drill_radius_px(Nm::from_um(300), 2e-6), None);

        // Exactly at threshold (0.5 px) and above: returned unclamped.
        let at_threshold = drill_radius_px(Nm::from_mm(1.0), 1e-6).expect("0.5 px should render");
        assert!((at_threshold - 0.5).abs() < 1e-6);

        let zoomed_in = drill_radius_px(Nm::from_um(300), 2e-5).expect("3.0 px should render");
        assert!((zoomed_in - 3.0).abs() < 1e-6);
    }
}
