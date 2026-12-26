//! Unified configuration for [`PourPipeline`](crate::PourPipeline) and
//! [`PostPourRouter`](crate::PostPourRouter) aligned with ADRs 0008–0012.

use pcb_core::Nm;
use serde::{Deserialize, Serialize};

/// Default minimum padless **Dead Copper** island area to rescue and multi-stitch (`10 mm²`).
pub const DEFAULT_MIN_RESCUE_ISLAND_AREA_NM2: u128 = 10_000_000_000_000;

/// Default minimum center-to-center spacing for multi-stitching rescued islands (`5.0 mm`).
pub const DEFAULT_ISLAND_STITCH_SPACING_NM: i64 = 5_000_000;

/// Default maximum outer Tier 3 targeted rip-up-and-reroute iterations (`3`).
pub const DEFAULT_MAX_RECOVERY_ITERATIONS: u32 = 3;

/// Default maximum centerline distance for **Return-Path Vias** (`2.0 mm`, ADR-0010).
pub const DEFAULT_RETURN_PATH_MAX_DISTANCE_NM: i64 = 2_000_000;

/// Default arc-length spacing for board-edge **Via Fences** (`3.0 mm`, ADR-0010).
pub const DEFAULT_VIA_FENCE_SPACING_NM: i64 = 3_000_000;

/// Default extra inward offset beyond `max(min_edge_clearance, extra_clearance) + via_diameter / 2`
/// for board-edge **Via Fences** (`0.25 mm`, ADR-0010).
pub const DEFAULT_VIA_FENCE_EXTRA_INSET_NM: i64 = 250_000;

/// Default lattice pitch for periodic EMI stitching grids (`5.0 mm`, ADR-0010).
pub const DEFAULT_STITCH_GRID_PITCH_NM: i64 = 5_000_000;

/// Lattice geometry pattern for optional periodic EMI stitching grids (ADR-0010).
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum GridPattern {
    /// Staggered (half-pitch offset on alternating rows) lattice — default per ADR-0010.
    #[default]
    Staggered,
    /// Axis-aligned orthogonal lattice.
    Orthogonal,
}

/// Optional **Return-Path Via** placement policy near layer-transitioning signal vias (ADR-0010).
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct ReturnPathStitchConfig {
    /// Maximum **Centerline Distance** in nanometers from a qualifying signal via (`2.0 mm` default).
    pub max_distance_nm: i64,
    /// Optional deterministic cap on **Return-Path Vias** placed by this pass (`None` = unlimited).
    pub max_vias: Option<usize>,
}

impl Default for ReturnPathStitchConfig {
    fn default() -> Self {
        Self {
            max_distance_nm: DEFAULT_RETURN_PATH_MAX_DISTANCE_NM,
            max_vias: None,
        }
    }
}

/// Optional perimeter **Via Fence** policy along the board edge (ADR-0010).
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct ViaFenceConfig {
    /// Arc-length spacing between fence vias in nanometers (`3.0 mm` default).
    pub spacing_nm: i64,
    /// Optional explicit inset from the board edge in nanometers; clamped to legal minimum.
    pub perimeter_offset_nm: Option<i64>,
    /// Also fence interior board cutouts when `true` (`false` default).
    pub include_cutouts: bool,
    /// Optional deterministic cap on **Via Fence** vias placed by this pass (`None` = unlimited).
    pub max_vias: Option<usize>,
}

impl Default for ViaFenceConfig {
    fn default() -> Self {
        Self {
            spacing_nm: DEFAULT_VIA_FENCE_SPACING_NM,
            perimeter_offset_nm: None,
            include_cutouts: false,
            max_vias: None,
        }
    }
}

/// Optional periodic EMI stitching grid policy (ADR-0010).
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct StitchGridConfig {
    /// Grid lattice pitch in nanometers (`5.0 mm` default).
    pub pitch_nm: i64,
    /// Lattice pattern (`Staggered` default).
    pub pattern: GridPattern,
    /// Optional deterministic cap on periodic grid vias placed by this pass (`None` = unlimited).
    pub max_vias: Option<usize>,
}

impl Default for StitchGridConfig {
    fn default() -> Self {
        Self {
            pitch_nm: DEFAULT_STITCH_GRID_PITCH_NM,
            pattern: GridPattern::Staggered,
            max_vias: None,
        }
    }
}

/// Optional EMI and return-path **Stitching Via** policies (all disabled by default per ADR-0010).
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct EmiStitchingConfig {
    /// Optional net-name allowlist restricting EMI stitching; `None` targets all nets with
    /// poured **Filled Copper Zones** on `>= 2` distinct layers.
    pub target_nets: Option<Vec<String>>,
    /// Extra clearance safety margin in nanometers added on top of DRC clearances (`0` default).
    pub extra_clearance_nm: i64,
    /// Optional deterministic cap on total EMI vias placed across all enabled passes
    /// (`None` = unlimited).
    pub max_vias: Option<usize>,
    /// Optional **Return-Path Via** placement policy (`None` = disabled).
    pub return_path: Option<ReturnPathStitchConfig>,
    /// Optional board-edge **Via Fence** policy (`None` = disabled).
    pub edge_fence: Option<ViaFenceConfig>,
    /// Optional periodic stitching grid policy (`None` = disabled).
    pub grid: Option<StitchGridConfig>,
}

impl EmiStitchingConfig {
    /// Returns `true` if at least one optional EMI stitching sub-policy is enabled.
    pub const fn is_enabled(&self) -> bool {
        self.return_path.is_some() || self.edge_fence.is_some() || self.grid.is_some()
    }

    /// Convenience preset enabling **Return-Path Vias**, outer-perimeter **Via Fence**, and
    /// periodic staggered stitching grid with ADR-0010 defaults.
    pub fn recommended() -> Self {
        Self {
            target_nets: None,
            extra_clearance_nm: 0,
            max_vias: None,
            return_path: Some(ReturnPathStitchConfig::default()),
            edge_fence: Some(ViaFenceConfig::default()),
            grid: Some(StitchGridConfig::default()),
        }
    }
}

/// Unified, engine-agnostic configuration for [`PourPipeline`](crate::PourPipeline) and
/// [`PostPourRouter`](crate::PostPourRouter) (ADR-0008, ADR-0009, ADR-0010, ADR-0012).
///
/// Supports partial JSON deserialization via `#[serde(default)]`.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct PourPipelineConfig {
    /// Minimum padless **Dead Copper** island area to rescue and multi-stitch, in `nm²`.
    /// Defaults to `10 mm²` (`10_000_000_000_000 nm²`, ADR-0008).
    pub min_rescue_island_area_nm2: u128,
    /// Minimum center-to-center spacing between multi-stitching vias inside a rescued
    /// **Dead Copper** island, in nanometers. Defaults to `5.0 mm` (`5_000_000 nm`, ADR-0008).
    pub island_stitch_spacing_nm: i64,
    /// Maximum outer Tier 3 targeted rip-up-and-reroute iterations (`3` default, ADR-0008).
    pub max_recovery_iterations: u32,
    /// Optional maximum radial search distance for pre-route **Plane Fanout** escape vias, in
    /// nanometers. When `None`, defaults to `2 * (via_diameter.max(track_w) + effective_clearance)`
    /// capped at `(2 * (via_diameter + effective_clearance)).max(3.0 mm)` (ADR-0009, ADR-0014).
    pub fanout_max_radius_nm: Option<i64>,
    /// Optional maximum radial search distance for Tier 1 off-grid dog-bone fanout vias, in
    /// nanometers. When `None`, defaults to `2 * (via_diameter.max(track_w) + effective_clearance)`
    /// capped at `(2 * (via_diameter + effective_clearance)).max(3.0 mm)` (ADR-0014).
    pub dogbone_max_radius_nm: Option<i64>,
    /// Allow routing tracks on `LayerRole::Power` layers as a penalized fallback
    /// (`false` default, ADR-0009).
    pub allow_power_layer_tracks: bool,
    /// Emit merged inner + pipeline [`DebugOverlay`](pcb_core::DebugOverlay) layers
    /// (`true` default, ADR-0012).
    pub emit_debug_overlay: bool,
    /// Optional EMI and return-path **Stitching Via** policies (ADR-0010; all `None` by default).
    pub emi: EmiStitchingConfig,
}

impl Default for PourPipelineConfig {
    fn default() -> Self {
        Self {
            min_rescue_island_area_nm2: DEFAULT_MIN_RESCUE_ISLAND_AREA_NM2,
            island_stitch_spacing_nm: DEFAULT_ISLAND_STITCH_SPACING_NM,
            max_recovery_iterations: DEFAULT_MAX_RECOVERY_ITERATIONS,
            fanout_max_radius_nm: None,
            dogbone_max_radius_nm: None,
            allow_power_layer_tracks: false,
            emit_debug_overlay: true,
            emi: EmiStitchingConfig::default(),
        }
    }
}

/// Resolve the radial search limit for **Plane Fanout** and Tier-1 off-grid dog-bone escape stubs.
///
/// Explicit `Some(r)` overrides verbatim (clamped at `>= 0`). When `None`, defaults to
/// `2 * (via_diameter.max(track_w) + eff_clr)` capped at
/// `(2 * (via_diameter + eff_clr)).max(3.0 mm)` (ADR-0014).
pub(crate) fn resolve_escape_max_radius_nm(
    override_nm: Option<i64>,
    via_diameter: Nm,
    track_w: Nm,
    eff_clr: Nm,
) -> i64 {
    if let Some(r) = override_nm {
        return r.max(0);
    }
    let scaled = 2_i64.saturating_mul(via_diameter.0.max(track_w.0).saturating_add(eff_clr.0));
    let cap = 2_i64
        .saturating_mul(via_diameter.0.saturating_add(eff_clr.0))
        .max(Nm::from_mm(3.0).0);
    scaled.min(cap).max(0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn config_defaults_match_adrs() {
        let cfg = PourPipelineConfig::default();
        assert_eq!(cfg.min_rescue_island_area_nm2, 10_000_000_000_000);
        assert_eq!(cfg.island_stitch_spacing_nm, 5_000_000);
        assert_eq!(cfg.max_recovery_iterations, 3);
        assert_eq!(cfg.fanout_max_radius_nm, None);
        assert_eq!(cfg.dogbone_max_radius_nm, None);
        assert!(!cfg.allow_power_layer_tracks);
        assert!(cfg.emit_debug_overlay);
        assert_eq!(cfg.emi, EmiStitchingConfig::default());
        assert!(!cfg.emi.is_enabled());
        assert!(cfg.emi.return_path.is_none());
        assert!(cfg.emi.edge_fence.is_none());
        assert!(cfg.emi.grid.is_none());

        let rec = EmiStitchingConfig::recommended();
        assert!(rec.is_enabled());
        assert_eq!(rec.return_path, Some(ReturnPathStitchConfig::default()));
        assert_eq!(rec.edge_fence, Some(ViaFenceConfig::default()));
        assert_eq!(rec.grid, Some(StitchGridConfig::default()));
    }

    #[test]
    fn config_supports_partial_json_deserialization() {
        let empty: PourPipelineConfig = serde_json::from_str("{}").expect("empty object");
        assert_eq!(empty, PourPipelineConfig::default());

        let partial: PourPipelineConfig = serde_json::from_str(
            r#"{
                "max_recovery_iterations": 5,
                "emit_debug_overlay": false,
                "emi": {
                    "return_path": {},
                    "grid": { "pattern": "orthogonal" }
                }
            }"#,
        )
        .expect("partial json");

        assert_eq!(partial.max_recovery_iterations, 5);
        assert!(!partial.emit_debug_overlay);
        assert_eq!(
            partial.min_rescue_island_area_nm2,
            DEFAULT_MIN_RESCUE_ISLAND_AREA_NM2
        );
        assert_eq!(
            partial.island_stitch_spacing_nm,
            DEFAULT_ISLAND_STITCH_SPACING_NM
        );
        assert_eq!(
            partial.emi.return_path,
            Some(ReturnPathStitchConfig {
                max_distance_nm: DEFAULT_RETURN_PATH_MAX_DISTANCE_NM,
                max_vias: None,
            })
        );
        assert_eq!(
            partial.emi.grid,
            Some(StitchGridConfig {
                pitch_nm: DEFAULT_STITCH_GRID_PITCH_NM,
                pattern: GridPattern::Orthogonal,
                max_vias: None,
            })
        );
        assert!(partial.emi.edge_fence.is_none());
    }

    #[test]
    fn resolve_escape_max_radius_scales_and_caps_and_honors_override() {
        let clr = Nm::from_mm(0.2);

        // Narrow trace (track_w < via_diameter): 2 * (0.6 + 0.2) = 1.6 mm.
        assert_eq!(
            resolve_escape_max_radius_nm(None, Nm::from_mm(0.6), Nm::from_mm(0.2), clr),
            Nm::from_mm(1.6).0
        );
        // Wide trace (track_w > via_diameter): 2 * (1.0 + 0.2) = 2.4 mm.
        assert_eq!(
            resolve_escape_max_radius_nm(None, Nm::from_mm(0.6), Nm::from_mm(1.0), clr),
            Nm::from_mm(2.4).0
        );
        // Very wide trace: 2 * (2.5 + 0.2) = 5.4 mm -> capped at 3.0 mm.
        assert_eq!(
            resolve_escape_max_radius_nm(None, Nm::from_mm(0.6), Nm::from_mm(2.5), clr),
            Nm::from_mm(3.0).0
        );
        // Huge via: 2 * (2.0 + 0.2) = 4.4 mm -> cap is max(4.4 mm, 3.0 mm) = 4.4 mm.
        assert_eq!(
            resolve_escape_max_radius_nm(None, Nm::from_mm(2.0), Nm::from_mm(0.2), clr),
            Nm::from_mm(4.4).0
        );
        // Explicit Some(r) overrides verbatim.
        assert_eq!(
            resolve_escape_max_radius_nm(Some(900_000), Nm::from_mm(0.6), Nm::from_mm(1.0), clr),
            900_000
        );
        assert_eq!(
            resolve_escape_max_radius_nm(Some(0), Nm::from_mm(0.6), Nm::from_mm(1.0), clr),
            0
        );
    }
}
