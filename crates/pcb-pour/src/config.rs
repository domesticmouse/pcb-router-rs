//! Unified configuration for [`PourPipeline`](crate::PourPipeline) and
//! [`PostPourRouter`](crate::PostPourRouter) aligned with ADRs 0008–0012.

use pcb_core::Nm;
use serde::{Deserialize, Serialize};

/// Serde adapter serializing [`Nm`] as a raw `i64` nanometer integer on the wire so
/// Tier 0 `pcb-core` remains zero-dependency (ADR-0013).
mod nm_serde {
    use pcb_core::Nm;
    use serde::{Deserialize, Deserializer, Serializer};

    pub(crate) fn serialize<S: Serializer>(val: &Nm, serializer: S) -> Result<S::Ok, S::Error> {
        serializer.serialize_i64(val.0)
    }

    pub(crate) fn deserialize<'de, D: Deserializer<'de>>(deserializer: D) -> Result<Nm, D::Error> {
        i64::deserialize(deserializer).map(Nm)
    }
}

/// Serde adapter serializing `Option<Nm>` as a nullable raw `i64` nanometer integer on the wire.
mod opt_nm_serde {
    use pcb_core::Nm;
    use serde::{Deserialize, Deserializer, Serializer};

    pub(crate) fn serialize<S: Serializer>(
        val: &Option<Nm>,
        serializer: S,
    ) -> Result<S::Ok, S::Error> {
        match val {
            Some(nm) => serializer.serialize_some(&nm.0),
            None => serializer.serialize_none(),
        }
    }

    pub(crate) fn deserialize<'de, D: Deserializer<'de>>(
        deserializer: D,
    ) -> Result<Option<Nm>, D::Error> {
        Option::<i64>::deserialize(deserializer).map(|opt| opt.map(Nm))
    }
}

/// Default minimum padless **Dead Copper** island area to rescue and multi-stitch (`10 mm²`).
pub const DEFAULT_MIN_RESCUE_ISLAND_AREA_NM2: u128 = 10_000_000_000_000;

/// Default minimum center-to-center spacing for multi-stitching rescued islands (`5.0 mm`).
pub const DEFAULT_ISLAND_STITCH_SPACING: Nm = Nm(5_000_000);

/// Default maximum outer Tier 3 targeted rip-up-and-reroute iterations (`3`).
pub const DEFAULT_MAX_RECOVERY_ITERATIONS: u32 = 3;

/// Default maximum centerline distance for **Return-Path Vias** (`2.0 mm`, ADR-0010).
pub const DEFAULT_RETURN_PATH_MAX_DISTANCE: Nm = Nm(2_000_000);

/// Default arc-length spacing for board-edge **Via Fences** (`3.0 mm`, ADR-0010).
pub const DEFAULT_VIA_FENCE_SPACING: Nm = Nm(3_000_000);

/// Default extra inward offset beyond `max(min_edge_clearance, extra_clearance) + via_diameter / 2`
/// for board-edge **Via Fences** (`0.25 mm`, ADR-0010).
pub const DEFAULT_VIA_FENCE_EXTRA_INSET: Nm = Nm(250_000);

/// Default lattice pitch for periodic EMI stitching grids (`5.0 mm`, ADR-0010).
pub const DEFAULT_STITCH_GRID_PITCH: Nm = Nm(5_000_000);

/// Default minimum cross-layer **Stitching Via** floor per eligible poured net (`4`, ADR-0010).
pub const DEFAULT_SPARSE_FLOOR_MIN_VIAS: usize = 4;

/// Default preferred minimum **Centerline Distance** between sparse-board floor vias
/// (`5.0 mm`, ADR-0010).
pub const DEFAULT_SPARSE_FLOOR_MIN_SPACING: Nm = Nm(5_000_000);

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
    /// Maximum **Centerline Distance** from a qualifying signal via (`2.0 mm` default).
    #[serde(rename = "max_distance_nm", with = "nm_serde")]
    pub max_distance: Nm,
    /// Optional deterministic cap on **Return-Path Vias** placed by this pass (`None` = unlimited).
    pub max_vias: Option<usize>,
}

impl Default for ReturnPathStitchConfig {
    fn default() -> Self {
        Self {
            max_distance: DEFAULT_RETURN_PATH_MAX_DISTANCE,
            max_vias: None,
        }
    }
}

/// Optional perimeter **Via Fence** policy along the board edge (ADR-0010).
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct ViaFenceConfig {
    /// Arc-length spacing between fence vias (`3.0 mm` default).
    #[serde(rename = "spacing_nm", with = "nm_serde")]
    pub spacing: Nm,
    /// Optional explicit inset from the board edge; clamped to legal minimum.
    #[serde(rename = "perimeter_offset_nm", with = "opt_nm_serde")]
    pub perimeter_offset: Option<Nm>,
    /// Also fence interior board cutouts when `true` (`false` default).
    pub include_cutouts: bool,
    /// Optional deterministic cap on **Via Fence** vias placed by this pass (`None` = unlimited).
    pub max_vias: Option<usize>,
}

impl Default for ViaFenceConfig {
    fn default() -> Self {
        Self {
            spacing: DEFAULT_VIA_FENCE_SPACING,
            perimeter_offset: None,
            include_cutouts: false,
            max_vias: None,
        }
    }
}

/// Optional periodic EMI stitching grid policy (ADR-0010).
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct StitchGridConfig {
    /// Grid lattice pitch (`5.0 mm` default).
    #[serde(rename = "pitch_nm", with = "nm_serde")]
    pub pitch: Nm,
    /// Lattice pattern (`Staggered` default).
    pub pattern: GridPattern,
    /// Optional deterministic cap on periodic grid vias placed by this pass (`None` = unlimited).
    pub max_vias: Option<usize>,
}

impl Default for StitchGridConfig {
    fn default() -> Self {
        Self {
            pitch: DEFAULT_STITCH_GRID_PITCH,
            pattern: GridPattern::Staggered,
            max_vias: None,
        }
    }
}

/// Optional sparse-board **Stitching Via** floor policy (ADR-0010, Stage 3b Pass 4).
///
/// Ensures every eligible multi-layer poured net has at least `min_vias` cross-layer
/// **Through-Vias** contacting `>= 2` poured layers (excluding **Through-Hole Pads (THT)**),
/// adding `0` vias on dense boards that already meet the floor.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct SparseStitchFloorConfig {
    /// Minimum number of cross-layer same-net **Through-Vias** contacting `>= 2` poured layers
    /// (`4` default; `0` disables placement).
    pub min_vias: usize,
    /// Preferred minimum **Centerline Distance** between floor vias and existing cross-layer
    /// same-net vias (`5.0 mm` default; relaxed to `min_spacing / 2` and then unconstrained
    /// legal overlap on small boards).
    #[serde(rename = "min_spacing_nm", with = "nm_serde")]
    pub min_spacing: Nm,
}

impl Default for SparseStitchFloorConfig {
    fn default() -> Self {
        Self {
            min_vias: DEFAULT_SPARSE_FLOOR_MIN_VIAS,
            min_spacing: DEFAULT_SPARSE_FLOOR_MIN_SPACING,
        }
    }
}

/// EMI and return-path **Stitching Via** policies (ADR-0010).
///
/// By default (`EmiStitchingConfig::default()`), lightweight **Return-Path Vias** and the
/// sparse-board stitching floor (`sparse_floor`) are enabled while board-edge **Via Fences**
/// and periodic stitching grids remain opt-in (`None`). Use [`EmiStitchingConfig::disabled`]
/// to disable all Stage 3b passes or [`EmiStitchingConfig::recommended`] for full shielding.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct EmiStitchingConfig {
    /// Optional net-name allowlist restricting EMI stitching; `None` targets all nets with
    /// poured **Filled Copper Zones** on `>= 2` distinct layers.
    pub target_nets: Option<Vec<String>>,
    /// Extra clearance safety margin added on top of DRC clearances (`0` default).
    #[serde(rename = "extra_clearance_nm", with = "nm_serde")]
    pub extra_clearance: Nm,
    /// Optional deterministic cap on total EMI vias placed across all enabled passes
    /// (`None` = unlimited).
    pub max_vias: Option<usize>,
    /// **Return-Path Via** placement policy (`Some(default)` by default; `None` = disabled).
    pub return_path: Option<ReturnPathStitchConfig>,
    /// Optional board-edge **Via Fence** policy (`None` = disabled).
    pub edge_fence: Option<ViaFenceConfig>,
    /// Optional periodic stitching grid policy (`None` = disabled).
    pub grid: Option<StitchGridConfig>,
    /// Sparse-board **Stitching Via** floor policy (`Some(default)` by default; `None` = disabled).
    pub sparse_floor: Option<SparseStitchFloorConfig>,
}

impl Default for EmiStitchingConfig {
    fn default() -> Self {
        Self {
            target_nets: None,
            extra_clearance: Nm(0),
            max_vias: None,
            return_path: Some(ReturnPathStitchConfig::default()),
            edge_fence: None,
            grid: None,
            sparse_floor: Some(SparseStitchFloorConfig::default()),
        }
    }
}

impl EmiStitchingConfig {
    /// Returns `true` if at least one EMI stitching sub-policy is enabled.
    pub const fn is_enabled(&self) -> bool {
        self.return_path.is_some()
            || self.edge_fence.is_some()
            || self.grid.is_some()
            || self.sparse_floor.is_some()
    }

    /// Preset disabling all four Stage 3b EMI stitching sub-policies (`is_enabled() == false`).
    pub const fn disabled() -> Self {
        Self {
            target_nets: None,
            extra_clearance: Nm(0),
            max_vias: None,
            return_path: None,
            edge_fence: None,
            grid: None,
            sparse_floor: None,
        }
    }

    /// Opt-in full-shielding preset enabling **Return-Path Vias**, outer-perimeter **Via Fence**,
    /// periodic staggered stitching grid, and sparse-board stitching floor with ADR-0010 defaults.
    pub fn recommended() -> Self {
        Self {
            target_nets: None,
            extra_clearance: Nm(0),
            max_vias: None,
            return_path: Some(ReturnPathStitchConfig::default()),
            edge_fence: Some(ViaFenceConfig::default()),
            grid: Some(StitchGridConfig::default()),
            sparse_floor: Some(SparseStitchFloorConfig::default()),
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
    /// **Dead Copper** island. Defaults to `5.0 mm` (`5_000_000 nm`, ADR-0008).
    #[serde(rename = "island_stitch_spacing_nm", with = "nm_serde")]
    pub island_stitch_spacing: Nm,
    /// Maximum outer Tier 3 targeted rip-up-and-reroute iterations (`3` default, ADR-0008).
    pub max_recovery_iterations: u32,
    /// Optional maximum radial search distance for pre-route **Plane Fanout** escape vias.
    /// When `None`, defaults to `2 * (via_diameter.max(track_w) + effective_clearance)`
    /// capped at `(2 * (via_diameter + effective_clearance)).max(3.0 mm)` (ADR-0009, ADR-0014).
    #[serde(rename = "fanout_max_radius_nm", with = "opt_nm_serde")]
    pub fanout_max_radius: Option<Nm>,
    /// Optional maximum radial search distance for Tier 1 off-grid dog-bone fanout vias.
    /// When `None`, defaults to `2 * (via_diameter.max(track_w) + effective_clearance)`
    /// capped at `(2 * (via_diameter + effective_clearance)).max(3.0 mm)` (ADR-0014).
    #[serde(rename = "dogbone_max_radius_nm", with = "opt_nm_serde")]
    pub dogbone_max_radius: Option<Nm>,
    /// Allow routing tracks on `LayerRole::Power` layers as a penalized fallback
    /// (`false` default, ADR-0009).
    pub allow_power_layer_tracks: bool,
    /// Emit merged inner + pipeline [`DebugOverlay`](pcb_core::DebugOverlay) layers
    /// (`true` default, ADR-0012).
    pub emit_debug_overlay: bool,
    /// EMI and return-path **Stitching Via** policies (ADR-0010; `return_path` and `sparse_floor`
    /// enabled by default, `edge_fence` and `grid` opt-in).
    pub emi: EmiStitchingConfig,
}

impl Default for PourPipelineConfig {
    fn default() -> Self {
        Self {
            min_rescue_island_area_nm2: DEFAULT_MIN_RESCUE_ISLAND_AREA_NM2,
            island_stitch_spacing: DEFAULT_ISLAND_STITCH_SPACING,
            max_recovery_iterations: DEFAULT_MAX_RECOVERY_ITERATIONS,
            fanout_max_radius: None,
            dogbone_max_radius: None,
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
    override_radius: Option<Nm>,
    via_diameter: Nm,
    track_w: Nm,
    eff_clr: Nm,
) -> i64 {
    if let Some(r) = override_radius {
        return r.0.max(0);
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
        assert_eq!(cfg.island_stitch_spacing, Nm(5_000_000));
        assert_eq!(cfg.island_stitch_spacing, DEFAULT_ISLAND_STITCH_SPACING);
        assert_eq!(cfg.max_recovery_iterations, 3);
        assert_eq!(cfg.fanout_max_radius, None);
        assert_eq!(cfg.dogbone_max_radius, None);
        assert!(!cfg.allow_power_layer_tracks);
        assert!(cfg.emit_debug_overlay);
        assert_eq!(cfg.emi, EmiStitchingConfig::default());
        assert_eq!(cfg.emi.extra_clearance, Nm(0));
        assert!(cfg.emi.is_enabled());
        assert_eq!(cfg.emi.return_path, Some(ReturnPathStitchConfig::default()));
        assert!(cfg.emi.edge_fence.is_none());
        assert!(cfg.emi.grid.is_none());
        assert_eq!(
            cfg.emi.sparse_floor,
            Some(SparseStitchFloorConfig::default())
        );
        assert_eq!(
            cfg.emi.sparse_floor.as_ref().unwrap().min_vias,
            DEFAULT_SPARSE_FLOOR_MIN_VIAS
        );
        assert_eq!(
            cfg.emi.sparse_floor.as_ref().unwrap().min_spacing,
            DEFAULT_SPARSE_FLOOR_MIN_SPACING
        );

        let dis = EmiStitchingConfig::disabled();
        assert!(!dis.is_enabled());
        assert!(dis.target_nets.is_none());
        assert_eq!(dis.extra_clearance, Nm(0));
        assert!(dis.max_vias.is_none());
        assert!(dis.return_path.is_none());
        assert!(dis.edge_fence.is_none());
        assert!(dis.grid.is_none());
        assert!(dis.sparse_floor.is_none());

        let only_sparse = EmiStitchingConfig {
            sparse_floor: Some(SparseStitchFloorConfig::default()),
            ..EmiStitchingConfig::disabled()
        };
        assert!(only_sparse.is_enabled());

        let rec = EmiStitchingConfig::recommended();
        assert!(rec.is_enabled());
        assert_eq!(rec.return_path, Some(ReturnPathStitchConfig::default()));
        assert_eq!(rec.edge_fence, Some(ViaFenceConfig::default()));
        assert_eq!(rec.grid, Some(StitchGridConfig::default()));
        assert_eq!(rec.sparse_floor, Some(SparseStitchFloorConfig::default()));
        assert_eq!(
            rec.return_path.unwrap().max_distance,
            DEFAULT_RETURN_PATH_MAX_DISTANCE
        );
        assert_eq!(rec.edge_fence.unwrap().spacing, DEFAULT_VIA_FENCE_SPACING);
        assert_eq!(rec.grid.unwrap().pitch, DEFAULT_STITCH_GRID_PITCH);
        assert_eq!(DEFAULT_VIA_FENCE_EXTRA_INSET, Nm(250_000));
        assert_eq!(DEFAULT_SPARSE_FLOOR_MIN_VIAS, 4);
        assert_eq!(DEFAULT_SPARSE_FLOOR_MIN_SPACING, Nm(5_000_000));
    }

    #[test]
    fn config_supports_partial_json_deserialization() {
        let empty: PourPipelineConfig = serde_json::from_str("{}").expect("empty object");
        assert_eq!(empty, PourPipelineConfig::default());

        let partial: PourPipelineConfig = serde_json::from_str(
            r#"{
                "max_recovery_iterations": 5,
                "fanout_max_radius_nm": 1500000,
                "dogbone_max_radius_nm": null,
                "emit_debug_overlay": false,
                "emi": {
                    "extra_clearance_nm": 125000,
                    "return_path": {},
                    "edge_fence": { "perimeter_offset_nm": 750000 },
                    "grid": { "pattern": "orthogonal" },
                    "sparse_floor": { "min_vias": 6 }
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
        assert_eq!(partial.island_stitch_spacing, DEFAULT_ISLAND_STITCH_SPACING);
        assert_eq!(partial.fanout_max_radius, Some(Nm(1_500_000)));
        assert_eq!(partial.dogbone_max_radius, None);
        assert_eq!(partial.emi.extra_clearance, Nm(125_000));
        assert_eq!(
            partial.emi.return_path,
            Some(ReturnPathStitchConfig {
                max_distance: DEFAULT_RETURN_PATH_MAX_DISTANCE,
                max_vias: None,
            })
        );
        assert_eq!(
            partial.emi.edge_fence,
            Some(ViaFenceConfig {
                spacing: DEFAULT_VIA_FENCE_SPACING,
                perimeter_offset: Some(Nm(750_000)),
                include_cutouts: false,
                max_vias: None,
            })
        );
        assert_eq!(
            partial.emi.grid,
            Some(StitchGridConfig {
                pitch: DEFAULT_STITCH_GRID_PITCH,
                pattern: GridPattern::Orthogonal,
                max_vias: None,
            })
        );
        assert_eq!(
            partial.emi.sparse_floor,
            Some(SparseStitchFloorConfig {
                min_vias: 6,
                min_spacing: DEFAULT_SPARSE_FLOOR_MIN_SPACING,
            })
        );

        let explicitly_disabled: PourPipelineConfig =
            serde_json::from_str(r#"{ "emi": { "return_path": null, "sparse_floor": null } }"#)
                .expect("explicit null disables defaults");
        assert!(!explicitly_disabled.emi.is_enabled());
        assert_eq!(explicitly_disabled.emi, EmiStitchingConfig::disabled());
    }

    #[test]
    fn config_json_round_trip_preserves_nm_wire_keys() {
        let cfg = PourPipelineConfig {
            min_rescue_island_area_nm2: 12_345_678_900_000,
            island_stitch_spacing: Nm(4_500_000),
            max_recovery_iterations: 4,
            fanout_max_radius: Some(Nm(1_800_000)),
            dogbone_max_radius: None,
            allow_power_layer_tracks: true,
            emit_debug_overlay: false,
            emi: EmiStitchingConfig {
                target_nets: Some(vec!["GND".to_string()]),
                extra_clearance: Nm(100_000),
                max_vias: Some(64),
                return_path: Some(ReturnPathStitchConfig {
                    max_distance: Nm(1_750_000),
                    max_vias: Some(12),
                }),
                edge_fence: Some(ViaFenceConfig {
                    spacing: Nm(2_500_000),
                    perimeter_offset: Some(Nm(600_000)),
                    include_cutouts: true,
                    max_vias: Some(24),
                }),
                grid: Some(StitchGridConfig {
                    pitch: Nm(4_000_000),
                    pattern: GridPattern::Orthogonal,
                    max_vias: Some(32),
                }),
                sparse_floor: Some(SparseStitchFloorConfig {
                    min_vias: 6,
                    min_spacing: Nm(3_500_000),
                }),
            },
        };

        let value = serde_json::to_value(&cfg).expect("serialize to json value");
        assert_eq!(value["island_stitch_spacing_nm"], 4_500_000);
        assert_eq!(value["fanout_max_radius_nm"], 1_800_000);
        assert!(value["dogbone_max_radius_nm"].is_null());
        assert_eq!(value["emi"]["extra_clearance_nm"], 100_000);
        assert_eq!(value["emi"]["return_path"]["max_distance_nm"], 1_750_000);
        assert_eq!(value["emi"]["edge_fence"]["spacing_nm"], 2_500_000);
        assert_eq!(value["emi"]["edge_fence"]["perimeter_offset_nm"], 600_000);
        assert_eq!(value["emi"]["grid"]["pitch_nm"], 4_000_000);
        assert_eq!(value["emi"]["sparse_floor"]["min_vias"], 6);
        assert_eq!(value["emi"]["sparse_floor"]["min_spacing_nm"], 3_500_000);

        // Ensure old/unrenamed keys are not emitted on the wire.
        assert!(value.get("island_stitch_spacing").is_none());
        assert!(value.get("fanout_max_radius").is_none());
        assert!(value.get("dogbone_max_radius").is_none());
        assert!(value["emi"].get("extra_clearance").is_none());
        assert!(value["emi"]["return_path"].get("max_distance").is_none());
        assert!(value["emi"]["edge_fence"].get("spacing").is_none());
        assert!(value["emi"]["edge_fence"].get("perimeter_offset").is_none());
        assert!(value["emi"]["grid"].get("pitch").is_none());
        assert!(value["emi"]["sparse_floor"].get("min_spacing").is_none());

        let json_str = serde_json::to_string(&cfg).expect("serialize to json string");
        let round_tripped: PourPipelineConfig =
            serde_json::from_str(&json_str).expect("deserialize from json string");
        assert_eq!(round_tripped, cfg);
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
            resolve_escape_max_radius_nm(
                Some(Nm(900_000)),
                Nm::from_mm(0.6),
                Nm::from_mm(1.0),
                clr
            ),
            900_000
        );
        assert_eq!(
            resolve_escape_max_radius_nm(Some(Nm(0)), Nm::from_mm(0.6), Nm::from_mm(1.0), clr),
            0
        );
    }
}
