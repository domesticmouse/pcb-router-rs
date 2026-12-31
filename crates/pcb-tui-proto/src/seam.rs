//! PROTOTYPE: Shared 5-method imperative `BoardRenderer` seam, `Camera`, `LayerVisibility`,
//! and 6-stage `pcb-ui` / ADR-0017 color/legibility constants (ticket #358).

use std::collections::BTreeMap;
use std::sync::Arc;

use pcb_core::{Board, LayerId, Rect};
use pcb_trace::FrameSnapshot;
use tgk::{FrameHandle, PixelRect, PixelSize};
use thiserror::Error;

/// Minimum allowed camera zoom (`px / nm`).
pub const MIN_ZOOM_PX_PER_NM: f64 = 1e-8;
/// Maximum allowed camera zoom (`px / nm`).
pub const MAX_ZOOM_PX_PER_NM: f64 = 1e-2;
/// Fit-to-board padding factor on each side (`5%` per side -> `1.10` total span).
pub const FIT_PADDING_FACTOR: f64 = 1.10;

/// Minimum screen-space radius (px) for copper circles (pads and via outer rings).
pub const MIN_COPPER_CIRCLE_RADIUS_PX: f32 = 0.75;
/// Minimum screen-space radius (px) below which drill holes are skipped rather than clamped up.
pub const MIN_DRILL_RADIUS_PX: f32 = 0.5;
/// Minimum screen-space stroke width (px) for tracks and pad rect sides.
pub const MIN_COPPER_STROKE_PX: f32 = 1.0;

/// Exact 6-stage `pcb-ui` / ADR-0017 sRGB palette constants.
pub mod palette {
    /// Stage 0 canvas backdrop (`#0f172a`, alpha `0xff`).
    pub const BACKDROP_RGB: [u8; 3] = [0x0f, 0x17, 0x2a];
    /// Stage 1 board substrate fill (`#0d2219`, alpha `0xff`).
    pub const SUBSTRATE_RGB: [u8; 3] = [0x0d, 0x22, 0x19];
    /// Stage 1 board outline & interior cutout stroke (`#facc15`, alpha `0xff`).
    pub const OUTLINE_RGB: [u8; 3] = [0xfa, 0xcc, 0x15];
    /// Stage 1 board outline stroke width in pixels (`1.5 px`).
    pub const OUTLINE_STROKE_PX: f32 = 1.5;
    /// Stage 1 cutout stroke width in pixels (`1.3 px`).
    pub const CUTOUT_STROKE_PX: f32 = 1.3;
    /// Stage 2 copper pour opacity (`0x40 / 255`).
    pub const POUR_ALPHA: u8 = 0x40;
    /// Stage 3 keepout fill (`#f97316`, alpha `0x38`).
    pub const KEEPOUT_FILL_RGB: [u8; 3] = [0xf9, 0x73, 0x16];
    /// Stage 3 keepout fill opacity (`0x38 / 255`).
    pub const KEEPOUT_FILL_ALPHA: u8 = 0x38;
    /// Stage 3 keepout stroke (`#fb923c`, alpha `0xff`, `1.0 px`).
    pub const KEEPOUT_STROKE_RGB: [u8; 3] = [0xfb, 0x92, 0x3c];
    /// Stage 3 keepout stroke width in pixels (`1.0 px`).
    pub const KEEPOUT_STROKE_PX: f32 = 1.0;
    /// Stage 4 copper track opacity (`0xe6 / 255`).
    pub const TRACK_ALPHA: u8 = 0xe6;
    /// Stage 5 THT / multi-layer pad copper (`#d4a017`).
    pub const THT_PAD_RGB: [u8; 3] = [0xd4, 0xa0, 0x17];
    /// Stage 5 pad copper opacity (`0xeb / 255`).
    pub const PAD_ALPHA: u8 = 0xeb;
    /// Stage 6 via outer copper ring (`#e2e8f0`, alpha `0xff`).
    pub const VIA_OUTER_RGB: [u8; 3] = [0xe2, 0xe8, 0xf0];
    /// Stage 5 & 6 drill hole fill (`#0f172a`, alpha `0xff`).
    pub const DRILL_RGB: [u8; 3] = BACKDROP_RGB;
    /// Fallback copper color for unknown layers (`#94a3b8`).
    pub const UNKNOWN_LAYER_RGB: [u8; 3] = [0x94, 0xa3, 0xb8];

    /// Parse `#rrggbb` hex string (from `pcb_core::layer_color`) to `[r, g, b]`.
    pub fn parse_hex_rgb(hex: &str) -> [u8; 3] {
        let trimmed = hex.trim_start_matches('#');
        if let Ok(v) = u32::from_str_radix(trimmed, 16) {
            [((v >> 16) & 0xff) as u8, ((v >> 8) & 0xff) as u8, (v & 0xff) as u8]
        } else {
            UNKNOWN_LAYER_RGB
        }
    }
}

/// Errors returned by [`BoardRenderer::render`].
#[derive(Debug, Error)]
pub enum RenderError {
    /// Target surface dimensions are empty or exceed renderer limits (`u16::MAX`).
    #[error("invalid surface dimensions {0}")]
    InvalidSurface(PixelSize),
    /// Board viewport sub-rectangle does not fit inside the surface dimensions.
    #[error("board rect {rect} exceeds surface {surface}")]
    BoardRectOutOfBounds { rect: PixelRect, surface: PixelSize },
}

/// Deep 5-method imperative renderer seam defined in ticket #348.
pub trait BoardRenderer {
    /// Replace the static board geometry (outline, cutouts, keepouts, pads, stackup).
    fn set_static_board(&mut self, board: Option<Arc<Board>>);
    /// Replace the dynamic routing frame (tracks, vias, pours, `pour_revision`).
    fn set_frame(&mut self, frame: Option<Arc<FrameSnapshot>>);
    /// Update per-layer and structural overlay visibility flags.
    fn set_visibility(&mut self, visibility: LayerVisibility);
    /// Update the 2D orthographic camera (`f64` nanometers).
    fn set_camera(&mut self, camera: Camera);
    /// Render the current scene inside `board_rect` of a `surface_size` `tgk::FrameBuffer`,
    /// stamp `FrameBuffer::damage_mut()`, and return a leased `tgk::FrameHandle`.
    fn render(
        &mut self,
        surface_size: PixelSize,
        board_rect: PixelRect,
    ) -> Result<FrameHandle, RenderError>;
}

/// Axis-aligned bounding box in board-center-relative `f32` millimeters.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct MmAabb {
    pub min_x: f32,
    pub min_y: f32,
    pub max_x: f32,
    pub max_y: f32,
}

impl MmAabb {
    pub const fn new(min_x: f32, min_y: f32, max_x: f32, max_y: f32) -> Self {
        Self {
            min_x,
            min_y,
            max_x,
            max_y,
        }
    }

    #[inline]
    pub fn intersects(&self, other: &Self) -> bool {
        self.max_x >= other.min_x
            && self.min_x <= other.max_x
            && self.max_y >= other.min_y
            && self.min_y <= other.max_y
    }
}

/// 2D orthographic camera mapping `pcb-core` nanometers (`+Y` up) to screen pixels (`+Y` down).
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct Camera {
    /// World X coordinate (nm) aligned with the board viewport left edge.
    pub pan_x_nm: f64,
    /// World Y coordinate (nm) aligned with the board viewport top edge.
    pub pan_y_nm: f64,
    /// Scale factor in screen pixels per nanometer, clamped to `[1e-8, 1e-2]`.
    pub zoom_px_per_nm: f64,
}

impl Default for Camera {
    fn default() -> Self {
        Self {
            pan_x_nm: 0.0,
            pan_y_nm: 0.0,
            zoom_px_per_nm: 1e-5,
        }
    }
}

impl Camera {
    /// Fit `outline` into a viewport of `(viewport_w_px, viewport_h_px)` with 5% padding per side.
    pub fn fit_board(&mut self, outline: Rect, viewport_w_px: f64, viewport_h_px: f64) -> bool {
        if !viewport_w_px.is_finite()
            || !viewport_h_px.is_finite()
            || viewport_w_px <= 0.0
            || viewport_h_px <= 0.0
        {
            return false;
        }
        let bw = (outline.width().0 as f64).max(1.0);
        let bh = (outline.height().0 as f64).max(1.0);
        let zoom_x = viewport_w_px / (bw * FIT_PADDING_FACTOR);
        let zoom_y = viewport_h_px / (bh * FIT_PADDING_FACTOR);
        let zoom = zoom_x
            .min(zoom_y)
            .clamp(MIN_ZOOM_PX_PER_NM, MAX_ZOOM_PX_PER_NM);

        let cx = (outline.min.x.0 as f64 + outline.max.x.0 as f64) * 0.5;
        let cy = (outline.min.y.0 as f64 + outline.max.y.0 as f64) * 0.5;
        self.zoom_px_per_nm = zoom;
        self.pan_x_nm = cx - (viewport_w_px * 0.5) / zoom;
        self.pan_y_nm = cy + (viewport_h_px * 0.5) / zoom;
        true
    }

    /// Pan the camera by a screen-space delta `(dx_px, dy_px)`.
    pub fn pan_by_px(&mut self, dx_px: f64, dy_px: f64) {
        self.pan_x_nm -= dx_px / self.zoom_px_per_nm;
        self.pan_y_nm += dy_px / self.zoom_px_per_nm;
    }

    /// Zoom around a local canvas point `(cursor_lx, cursor_ly)` by `factor`.
    pub fn zoom_at_local_px(&mut self, cursor_lx: f64, cursor_ly: f64, factor: f64) {
        if !factor.is_finite() || factor <= 0.0 {
            return;
        }
        let wx = self.pan_x_nm + cursor_lx / self.zoom_px_per_nm;
        let wy = self.pan_y_nm - cursor_ly / self.zoom_px_per_nm;
        let new_zoom = (self.zoom_px_per_nm * factor).clamp(MIN_ZOOM_PX_PER_NM, MAX_ZOOM_PX_PER_NM);
        self.zoom_px_per_nm = new_zoom;
        self.pan_x_nm = wx - cursor_lx / new_zoom;
        self.pan_y_nm = wy + cursor_ly / new_zoom;
    }

    /// Compute `(pan_x_mm, pan_y_mm, zoom_px_per_mm)` relative to `origin_nm`.
    #[inline]
    pub fn rel_mm_transform(&self, origin_nm: (i64, i64)) -> (f64, f64, f64) {
        let pan_x_mm = (self.pan_x_nm - origin_nm.0 as f64) * 1e-6;
        let pan_y_mm = (self.pan_y_nm - origin_nm.1 as f64) * 1e-6;
        let zoom_px_per_mm = self.zoom_px_per_nm * 1e6;
        (pan_x_mm, pan_y_mm, zoom_px_per_mm)
    }

    /// Visible AABB in board-center-relative `f32` mm for a viewport of `(vw, vh)` pixels.
    #[inline]
    pub fn visible_mm_aabb(&self, origin_nm: (i64, i64), vw: f64, vh: f64) -> MmAabb {
        let (pan_x_mm, pan_y_mm, zoom_px_per_mm) = self.rel_mm_transform(origin_nm);
        let inv_zoom = 1.0 / zoom_px_per_mm;
        let min_x = pan_x_mm as f32;
        let max_x = (pan_x_mm + vw.max(0.0) * inv_zoom) as f32;
        let max_y = pan_y_mm as f32;
        let min_y = (pan_y_mm - vh.max(0.0) * inv_zoom) as f32;
        MmAabb::new(min_x, min_y, max_x, max_y)
    }
}

/// Per-layer and structural overlay visibility flags (mirrors `pcb-ui/src/state.rs`).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct LayerVisibility {
    pub layers: BTreeMap<LayerId, bool>,
    pub outline: bool,
    pub pads: bool,
    pub vias: bool,
    pub keepouts: bool,
    pub pours: bool,
}

impl Default for LayerVisibility {
    fn default() -> Self {
        Self {
            layers: BTreeMap::new(),
            outline: true,
            pads: true,
            vias: true,
            keepouts: true,
            pours: true,
        }
    }
}

impl LayerVisibility {
    pub fn for_board(board: &Board) -> Self {
        let mut vis = Self::default();
        for layer in &board.layers {
            vis.layers.insert(layer.id, true);
        }
        vis
    }

    #[inline]
    pub fn is_layer_visible(&self, layer: LayerId) -> bool {
        self.layers.get(&layer).copied().unwrap_or(true)
    }
}

/// Convert a nanometer coordinate to board-center-relative `f32` millimeters.
#[inline]
pub fn nm_to_rel_mm(coord_nm: i64, origin_nm: i64) -> f32 {
    ((coord_nm - origin_nm) as f64 * 1e-6) as f32
}

/// Convert a nanometer length to `f32` millimeters.
#[inline]
pub fn nm_len_to_mm(len_nm: i64) -> f32 {
    (len_nm as f64 * 1e-6) as f32
}

/// Convert a nanometer diameter/extent to its half-extent in `f32` millimeters.
#[inline]
pub fn nm_half_to_mm(len_nm: i64) -> f32 {
    (len_nm as f64 * 0.5e-6) as f32
}

/// Validate `surface_size` and `board_rect` for rendering.
pub fn validate_viewport(surface_size: PixelSize, board_rect: PixelRect) -> Result<(), RenderError> {
    if surface_size.is_empty()
        || surface_size.width > u32::from(u16::MAX)
        || surface_size.height > u32::from(u16::MAX)
    {
        return Err(RenderError::InvalidSurface(surface_size));
    }
    let full = PixelRect::from_size(surface_size);
    if !board_rect.is_empty() && !full.covers(board_rect) {
        return Err(RenderError::BoardRectOutOfBounds {
            rect: board_rect,
            surface: surface_size,
        });
    }
    Ok(())
}
