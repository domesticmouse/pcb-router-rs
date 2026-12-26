//! In-repo exact-integer copper pour filler (`pcb-pour`).
//!
//! Turns a [`Board`]'s declared **Zone Outlines** (`board.zones`) and routed tracks/vias
//! into DRC-clean, hole-aware **Filled Copper Zones** using `i_overlay`'s exact `i64`
//! integer engine (`MathMode::Integer`), outward-conservative circumscribed obstacle halos,
//! inward-conservative board-edge/cutout insets, and morphological opening before
//! **Thermal Relief** spoke union.

#![forbid(unsafe_code)]
#![warn(missing_docs)]

mod config;
mod connectivity;
mod emi;
mod fanout;
mod filler;
pub mod geom;
mod pipeline;
mod recovery;
mod stitch;

use std::fmt;

use pcb_core::{Board, FilledPolygon, FilledZone, LayerId, NetId, RoutingSolution};

pub use crate::config::{
    DEFAULT_ISLAND_STITCH_SPACING_NM, DEFAULT_MAX_RECOVERY_ITERATIONS,
    DEFAULT_MIN_RESCUE_ISLAND_AREA_NM2, DEFAULT_RETURN_PATH_MAX_DISTANCE_NM,
    DEFAULT_STITCH_GRID_PITCH_NM, DEFAULT_VIA_FENCE_EXTRA_INSET_NM,
    DEFAULT_VIA_FENCE_SPACING_NM, EmiStitchingConfig, GridPattern, PourPipelineConfig,
    ReturnPathStitchConfig, StitchGridConfig, ViaFenceConfig,
};
pub use crate::filler::fill_zones;
pub use crate::pipeline::{PostPourRouter, PourPipeline};

/// Errors returned when pouring a board's **Zone Outlines**.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum PourError {
    /// An input or clearance-expanded coordinate exceeds `i_overlay`'s safe `i64` range
    /// (`[-2^62, 2^62 - 1]` nm).
    CoordinateOutOfRange {
        /// Human-readable description of the offending feature or operation.
        context: String,
    },
    /// A **Zone Outline** references a copper layer not present in `Board::layers`.
    InvalidLayer {
        /// Unknown layer identifier.
        layer: LayerId,
    },
    /// A **Zone Outline** has invalid geometry or pour parameters.
    InvalidZoneOutline {
        /// Zero-based index of the offending outline in `Board::zones`.
        zone_index: usize,
        /// Explanation of why the outline could not be poured.
        reason: String,
    },
}

impl fmt::Display for PourError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::CoordinateOutOfRange { context } => {
                write!(
                    f,
                    "coordinate exceeds i_overlay safe i64 range (±2^62 nm): {context}"
                )
            }
            Self::InvalidLayer { layer } => {
                write!(f, "zone outline references unknown layer {layer}")
            }
            Self::InvalidZoneOutline { zone_index, reason } => {
                write!(f, "invalid zone outline #{zone_index}: {reason}")
            }
        }
    }
}

impl std::error::Error for PourError {}

/// An isolated **Dead Copper** island detected during pour generation.
///
/// Exposed in [`PourResult::dead_copper`] for both pruned (`pruned == true`) and
/// retained (`pruned == false`) unconnected islands so downstream stitching and
/// debug-overlay passes can inspect them directly without re-running connectivity.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DeadCopperIsland {
    /// Electrical net of the dead copper island.
    pub net: NetId,
    /// Copper layer of the dead copper island.
    pub layer: LayerId,
    /// Hole-aware polygon geometry of the island.
    pub polygon: FilledPolygon,
    /// Net unsigned copper area (`outer \ union(holes)`) in `nm²`.
    pub area_nm2: u128,
    /// `true` if this island was pruned from [`PourResult::zones`] per `zone.island_removal`,
    /// or `false` if it was retained.
    pub pruned: bool,
}

/// Complete output of filling a board's **Zone Outlines**.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct PourResult {
    /// Resulting hole-aware **Filled Copper Zones** ready for `RoutingSolution::zones`.
    pub zones: Vec<FilledZone>,
    /// Isolated **Dead Copper** islands detected (both pruned and retained).
    pub dead_copper: Vec<DeadCopperIsland>,
}

/// Convenience wrapper around [`fill_zones`] taking a [`RoutingSolution`]'s tracks and vias.
pub fn fill_solution_zones(
    board: &Board,
    solution: &RoutingSolution,
) -> Result<PourResult, PourError> {
    fill_zones(board, &solution.tracks, &solution.vias)
}

#[cfg(test)]
mod tests {
    use pcb_core::{
        Board, IslandRemoval, LayerId, Nm, PadConnection, Point, Polygon, Rect, RoutingSolution,
        ZoneOutline,
    };

    use super::*;

    #[test]
    fn pour_error_display_formats_all_variants() {
        let e1 = PourError::CoordinateOutOfRange {
            context: "pad 0".to_string(),
        };
        assert!(e1.to_string().contains("pad 0"));
        let e2 = PourError::InvalidLayer {
            layer: LayerId(7),
        };
        assert!(e2.to_string().contains("7"));
        let e3 = PourError::InvalidZoneOutline {
            zone_index: 3,
            reason: "bad".to_string(),
        };
        let s3 = e3.to_string();
        assert!(s3.contains("#3") && s3.contains("bad"));
    }

    #[test]
    fn fill_solution_zones_forwards_tracks_and_vias() {
        let mut b = Board::builder("fill_solution_zones", Rect::from_mm(0.0, 0.0, 10.0, 10.0));
        let gnd = b.add_net("GND");
        b.add_smd_circle_pad(
            "U1.1",
            Point::mm(5.0, 5.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(gnd),
        );
        let mut board = b.build();
        board.zones.push(ZoneOutline {
            net: gnd,
            layer: LayerId::TOP,
            outline: Polygon::new(vec![
                Point::mm(1.0, 1.0),
                Point::mm(9.0, 1.0),
                Point::mm(9.0, 9.0),
                Point::mm(1.0, 9.0),
            ]),
            priority: 0,
            clearance: Nm::from_mm(0.2),
            pad_connection: PadConnection::Solid,
            min_thickness: Nm::from_mm(0.1),
            thermal_gap: Nm::from_mm(0.2),
            thermal_bridge_width: Nm::from_mm(0.3),
            island_removal: IslandRemoval::Always,
        });
        let sol = RoutingSolution::default();
        let res = fill_solution_zones(&board, &sol).unwrap();
        assert_eq!(res.zones.len(), 1);
        assert!(res.dead_copper.is_empty());
    }
}
