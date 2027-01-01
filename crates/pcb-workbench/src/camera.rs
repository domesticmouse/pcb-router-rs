//! Pure-math 2D orthographic board camera and world-space AABB culling.

use pcb_core::{Point as WorldPoint, Rect};

/// Minimum allowed camera zoom (`px / nm`).
pub const MIN_ZOOM_PX_PER_NM: f64 = 1e-8;
/// Maximum allowed camera zoom (`px / nm`).
pub const MAX_ZOOM_PX_PER_NM: f64 = 1e-2;
/// Fit-to-board padding factor on each side (`5%` per side -> `1.10` total span).
const FIT_PADDING_FACTOR: f64 = 1.10;

/// Convert a single nanometer coordinate to origin-relative `f32` millimeters using `i128`
/// subtraction to avoid `i64` overflow on extreme coordinates.
#[inline]
#[must_use]
pub fn nm_to_rel_mm(coord_nm: i64, origin_nm: i64) -> f32 {
    ((i128::from(coord_nm) - i128::from(origin_nm)) as f64 * 1e-6) as f32
}

/// Convert a nanometer length, radius, or dimension to `f32` millimeters.
#[inline]
#[must_use]
pub fn nm_len_to_mm(len_nm: i64) -> f32 {
    (len_nm as f64 * 1e-6) as f32
}

/// Convert a nanometer diameter or full extent to its half-length (radius / half-extent)
/// in `f32` millimeters.
#[inline]
#[must_use]
pub fn nm_half_to_mm(len_nm: i64) -> f32 {
    (len_nm as f64 * 0.5e-6) as f32
}

/// Axis-aligned bounding box in world nanometers (`f64`).
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct WorldAabb {
    /// Minimum X coordinate in nanometers.
    pub min_x: f64,
    /// Minimum Y coordinate in nanometers.
    pub min_y: f64,
    /// Maximum X coordinate in nanometers.
    pub max_x: f64,
    /// Maximum Y coordinate in nanometers.
    pub max_y: f64,
}

impl WorldAabb {
    /// Create a bounding box from min/max nanometer bounds.
    pub const fn new(min_x: f64, min_y: f64, max_x: f64, max_y: f64) -> Self {
        Self {
            min_x,
            min_y,
            max_x,
            max_y,
        }
    }

    /// Construct from a `pcb_core::Rect`.
    pub const fn from_rect(r: Rect) -> Self {
        Self {
            min_x: r.min.x.0 as f64,
            min_y: r.min.y.0 as f64,
            max_x: r.max.x.0 as f64,
            max_y: r.max.y.0 as f64,
        }
    }

    /// Compute the bounding box of a polygon vertex slice.
    pub fn from_points(pts: &[WorldPoint]) -> Option<Self> {
        let first = pts.first()?;
        let mut min_x = first.x.0 as f64;
        let mut min_y = first.y.0 as f64;
        let mut max_x = min_x;
        let mut max_y = min_y;
        for p in &pts[1..] {
            let x = p.x.0 as f64;
            let y = p.y.0 as f64;
            if x < min_x {
                min_x = x;
            }
            if y < min_y {
                min_y = y;
            }
            if x > max_x {
                max_x = x;
            }
            if y > max_y {
                max_y = y;
            }
        }
        Some(Self {
            min_x,
            min_y,
            max_x,
            max_y,
        })
    }

    /// Returns `true` if `self` and `other` overlap (inclusive of shared edges).
    pub fn intersects(&self, other: &Self) -> bool {
        self.max_x >= other.min_x
            && self.min_x <= other.max_x
            && self.max_y >= other.min_y
            && self.min_y <= other.max_y
    }
}

/// 2D orthographic camera mapping `pcb-core` nanometers (`+Y` up) to screen pixels (`+Y` down).
///
/// Subtraction from `(pan_x_nm, pan_y_nm)` happens in `f64` prior to scaling so large nanometer
/// coordinates never lose `f32` precision.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct Camera {
    /// World X coordinate (nm) aligned with the viewport left edge.
    pub pan_x_nm: f64,
    /// World Y coordinate (nm) aligned with the viewport top edge.
    pub pan_y_nm: f64,
    /// Scale factor in screen pixels per nanometer, clamped to
    /// `[MIN_ZOOM_PX_PER_NM, MAX_ZOOM_PX_PER_NM]`.
    pub zoom_px_per_nm: f64,
}

impl Default for Camera {
    fn default() -> Self {
        Self {
            pan_x_nm: 0.0,
            pan_y_nm: 0.0,
            zoom_px_per_nm: 1e-5, // 10 px / mm
        }
    }
}

impl Camera {
    /// Project a world coordinate `(wx_nm, wy_nm)` to local viewport pixels `(lx, ly)`.
    pub fn world_to_local_px(&self, wx_nm: f64, wy_nm: f64) -> (f64, f64) {
        let lx = (wx_nm - self.pan_x_nm) * self.zoom_px_per_nm;
        let ly = (self.pan_y_nm - wy_nm) * self.zoom_px_per_nm;
        (lx, ly)
    }

    /// Unproject a local viewport pixel `(lx, ly)` to world `(nm, nm)`.
    pub fn local_px_to_world(&self, lx: f64, ly: f64) -> (f64, f64) {
        let wx = self.pan_x_nm + lx / self.zoom_px_per_nm;
        let wy = self.pan_y_nm - ly / self.zoom_px_per_nm;
        (wx, wy)
    }

    /// Pan the camera by a screen-space drag delta `(dx_px, dy_px)`.
    pub fn pan_by_px(&mut self, dx_px: f64, dy_px: f64) {
        self.pan_x_nm -= dx_px / self.zoom_px_per_nm;
        self.pan_y_nm += dy_px / self.zoom_px_per_nm;
    }

    /// Zoom around a local viewport cursor point `(cursor_lx, cursor_ly)` by `factor`, keeping the
    /// world coordinate under the cursor invariant.
    pub fn zoom_at_local_px(&mut self, cursor_lx: f64, cursor_ly: f64, factor: f64) {
        if !factor.is_finite() || factor <= 0.0 {
            return;
        }
        let (wx, wy) = self.local_px_to_world(cursor_lx, cursor_ly);
        let new_zoom = (self.zoom_px_per_nm * factor).clamp(MIN_ZOOM_PX_PER_NM, MAX_ZOOM_PX_PER_NM);
        self.zoom_px_per_nm = new_zoom;
        self.pan_x_nm = wx - cursor_lx / new_zoom;
        self.pan_y_nm = wy + cursor_ly / new_zoom;
    }

    /// Fit `outline` into a viewport of `(viewport_w_px, viewport_h_px)` with 5% padding on each
    /// side. Returns `false` and leaves the camera unchanged for degenerate `<= 0` viewports.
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

    /// Compute the visible world-space AABB for a viewport of `(viewport_w_px, viewport_h_px)`.
    pub fn visible_world_aabb(&self, viewport_w_px: f64, viewport_h_px: f64) -> WorldAabb {
        let min_x = self.pan_x_nm;
        let max_x = self.pan_x_nm + viewport_w_px.max(0.0) / self.zoom_px_per_nm;
        let max_y = self.pan_y_nm;
        let min_y = self.pan_y_nm - viewport_h_px.max(0.0) / self.zoom_px_per_nm;
        WorldAabb::new(min_x, min_y, max_x, max_y)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn camera_projection_unprojection_round_trips_and_flips_y() {
        let cam = Camera {
            pan_x_nm: -5_000_000.0,
            pan_y_nm: 30_000_000.0,
            zoom_px_per_nm: 2e-5, // 20 px / mm
        };
        let wx = 12_500_000.0;
        let wy = 7_250_000.0;
        let (lx, ly) = cam.world_to_local_px(wx, wy);
        let (wx2, wy2) = cam.local_px_to_world(lx, ly);
        assert!((wx - wx2).abs() < 1e-3);
        assert!((wy - wy2).abs() < 1e-3);

        // Increasing world Y must decrease screen Y (+Y up -> +Y down).
        let (_, ly_low) = cam.world_to_local_px(wx, 0.0);
        let (_, ly_high) = cam.world_to_local_px(wx, 10_000_000.0);
        assert!(ly_high < ly_low);
    }

    #[test]
    fn camera_pan_shifts_world_origin_in_screen_direction() {
        let mut cam = Camera {
            pan_x_nm: 0.0,
            pan_y_nm: 10_000_000.0,
            zoom_px_per_nm: 1e-5, // 10 px / mm
        };
        let (lx0, ly0) = cam.world_to_local_px(5_000_000.0, 5_000_000.0);
        cam.pan_by_px(25.0, -15.0);
        let (lx1, ly1) = cam.world_to_local_px(5_000_000.0, 5_000_000.0);
        assert!((lx1 - (lx0 + 25.0)).abs() < 1e-6);
        assert!((ly1 - (ly0 - 15.0)).abs() < 1e-6);
    }

    #[test]
    fn camera_fit_board_handles_degenerate_zero_viewport() {
        let mut cam = Camera::default();
        let before = cam;
        let outline = Rect::from_mm(0.0, 0.0, 50.0, 30.0);
        assert!(!cam.fit_board(outline, 0.0, 0.0));
        assert!(!cam.fit_board(outline, 800.0, 0.0));
        assert!(!cam.fit_board(outline, -10.0, 600.0));
        assert_eq!(cam, before);

        // Non-zero viewport fits board centered with 5% padding.
        assert!(cam.fit_board(outline, 1000.0, 600.0));
        assert!(cam.zoom_px_per_nm >= MIN_ZOOM_PX_PER_NM);
        assert!(cam.zoom_px_per_nm <= MAX_ZOOM_PX_PER_NM);
        let (cx, cy) = cam.world_to_local_px(25_000_000.0, 15_000_000.0);
        assert!((cx - 500.0).abs() < 1e-6);
        assert!((cy - 300.0).abs() < 1e-6);
    }

    #[test]
    fn camera_cursor_anchored_zoom_preserves_world_point_under_cursor() {
        let mut cam = Camera::default();
        let outline = Rect::from_mm(0.0, 0.0, 100.0, 80.0);
        assert!(cam.fit_board(outline, 1200.0, 800.0));

        let cursor_lx = 342.5;
        let cursor_ly = 617.25;
        let before = cam.local_px_to_world(cursor_lx, cursor_ly);

        cam.zoom_at_local_px(cursor_lx, cursor_ly, 1.35);
        let after_in = cam.local_px_to_world(cursor_lx, cursor_ly);
        assert!((before.0 - after_in.0).abs() < 1e-3);
        assert!((before.1 - after_in.1).abs() < 1e-3);

        cam.zoom_at_local_px(cursor_lx, cursor_ly, 0.6);
        let after_out = cam.local_px_to_world(cursor_lx, cursor_ly);
        assert!((before.0 - after_out.0).abs() < 1e-3);
        assert!((before.1 - after_out.1).abs() < 1e-3);
    }

    #[test]
    fn world_aabb_culling_intersects_and_rejects_offscreen() {
        let mut cam = Camera::default();
        let outline = Rect::from_mm(0.0, 0.0, 40.0, 40.0);
        assert!(cam.fit_board(outline, 400.0, 400.0));
        let vis = cam.visible_world_aabb(400.0, 400.0);

        let inside = WorldAabb::from_rect(Rect::from_mm(10.0, 10.0, 20.0, 20.0));
        let edge_touching = WorldAabb::new(vis.max_x, vis.min_y, vis.max_x + 1000.0, vis.max_y);
        let far_right = WorldAabb::from_rect(Rect::from_mm(200.0, 10.0, 210.0, 20.0));
        let far_below = WorldAabb::from_rect(Rect::from_mm(10.0, -200.0, 20.0, -190.0));

        assert!(inside.intersects(&vis));
        assert!(edge_touching.intersects(&vis));
        assert!(!far_right.intersects(&vis));
        assert!(!far_below.intersects(&vis));
    }

    #[test]
    fn nm_conversion_helpers_handle_standard_and_extreme_i64_coordinates() {
        assert_eq!(nm_to_rel_mm(15_000_000, 5_000_000), 10.0);
        assert_eq!(nm_to_rel_mm(-5_000_000, 5_000_000), -10.0);
        assert_eq!(nm_len_to_mm(2_500_000), 2.5);
        assert_eq!(nm_half_to_mm(2_500_000), 1.25);

        // Extreme coordinates whose i64 difference would overflow must not panic.
        let extreme = nm_to_rel_mm(i64::MAX, i64::MIN);
        assert!(extreme.is_finite() && extreme > 0.0);
        let extreme_neg = nm_to_rel_mm(i64::MIN, i64::MAX);
        assert!(extreme_neg.is_finite() && extreme_neg < 0.0);
    }
}
