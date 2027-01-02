//! In-repo exact-integer copper pour filler (`pcb-pour`).
//!
//! Turns a [`Board`]'s declared **Zone Outlines** (`board.zones`) and routed tracks/vias
//! into DRC-clean, hole-aware **Filled Copper Zones** using `i_overlay`'s exact `i64`
//! integer engine (`MathMode::Integer`), outward-conservative circumscribed obstacle halos,
//! inward-conservative board-edge/cutout insets, and morphological opening before
//! **Thermal Relief** spoke union.

#![warn(missing_docs)]

mod config;
mod connectivity;
mod emi;
mod fanout;
mod filler;
pub mod geom;
mod legality;
mod pipeline;
mod recovery;
mod stitch;

use pcb_core::{Board, FilledPolygon, FilledZone, LayerId, NetId, PadId, RoutingSolution};

pub use crate::config::{
    DEFAULT_ISLAND_STITCH_SPACING, DEFAULT_MAX_RECOVERY_ITERATIONS,
    DEFAULT_MIN_RESCUE_ISLAND_AREA_NM2, DEFAULT_RETURN_PATH_MAX_DISTANCE,
    DEFAULT_SPARSE_FLOOR_MIN_SPACING, DEFAULT_SPARSE_FLOOR_MIN_VIAS, DEFAULT_STITCH_GRID_PITCH,
    DEFAULT_VIA_FENCE_EXTRA_INSET, DEFAULT_VIA_FENCE_SPACING, EmiStitchingConfig, GridPattern,
    PourPipelineConfig, ReturnPathStitchConfig, SparseStitchFloorConfig, StitchGridConfig,
    ViaFenceConfig,
};
pub use crate::filler::fill_zones;
pub use crate::pipeline::{PostPourRouter, PourPipeline};

/// Errors returned when pouring a board's **Zone Outlines**.
#[derive(Clone, Debug, PartialEq, Eq, thiserror::Error)]
pub enum PourError {
    /// An input or clearance-expanded coordinate exceeds `i_overlay`'s safe `i64` range
    /// (`[-2^62, 2^62 - 1]` nm).
    #[error("coordinate exceeds i_overlay safe i64 range (±2^62 nm): {context}")]
    CoordinateOutOfRange {
        /// Human-readable description of the offending feature or operation.
        context: String,
    },
    /// A **Zone Outline** references a copper layer not present in `Board::layers`.
    #[error("zone outline references unknown layer {layer}")]
    InvalidLayer {
        /// Unknown layer identifier.
        layer: LayerId,
    },
    /// A **Zone Outline** has invalid geometry or pour parameters.
    #[error("invalid zone outline #{zone_index}: {reason}")]
    InvalidZoneOutline {
        /// Zero-based index of the offending outline in `Board::zones`.
        zone_index: usize,
        /// Explanation of why the outline could not be poured.
        reason: String,
    },
}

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

/// A partially connected **Thermal Relief** pad that resolved fewer spokes than required by
/// `min_resolved_spokes` (`0 < resolved_spokes < required_spokes`).
///
/// Exposed diagnostically in [`PourResult::starved_thermals`] without silently falling back
/// to [`pcb_core::PadConnection::Solid`]. Matches `pcb-drc` and `kicad-cli 10.0.1` parity
/// (0-spoke pads are excluded; isolated 0-spoke pads are handled by connectivity recovery
/// and `UnconnectedNet`).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct StarvedThermalPad {
    /// Identifier of the starved pad.
    pub pad: PadId,
    /// Copper layer of the zone pour.
    pub layer: LayerId,
    /// Electrical net of the pad and zone.
    pub net: NetId,
    /// Number of thermal relief spokes that resolved (`1..=3`, strictly `< required_spokes`).
    pub resolved_spokes: u8,
    /// Required minimum number of resolved spokes (`> resolved_spokes`).
    pub required_spokes: u8,
}

/// A pre-union single-pad isolated thermal island detected on a layer enforcing
/// `min_resolved_spokes > 0` before spoke-to-pour unioning fuses separate islands across pads.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct IsolatedThermalIsland {
    /// Electrical net of the pad and zone.
    pub(crate) net: NetId,
    /// Copper layer of the zone pour.
    pub(crate) layer: LayerId,
    /// Sole pad touching this isolated island.
    pub(crate) pad: PadId,
    /// Polygon of the isolated island before spoke unioning.
    pub(crate) polygon: FilledPolygon,
}

/// Complete output of filling a board's **Zone Outlines**.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct PourResult {
    /// Resulting hole-aware **Filled Copper Zones** ready for `RoutingSolution::zones`.
    pub zones: Vec<FilledZone>,
    /// Isolated **Dead Copper** islands detected (both pruned and retained).
    pub dead_copper: Vec<DeadCopperIsland>,
    /// Partially connected **Thermal Relief** pads (`0 < resolved_spokes < required_spokes`)
    /// that resolved fewer spokes than required by `min_resolved_spokes`.
    pub starved_thermals: Vec<StarvedThermalPad>,
    /// Pre-union single-pad isolated thermal islands detected on layers enforcing
    /// `min_resolved_spokes > 0` before spoke-to-pour unioning fuses them across pads.
    pub(crate) isolated_thermal_islands: Vec<IsolatedThermalIsland>,
}

/// Convenience wrapper around [`fill_zones`] taking a [`RoutingSolution`]'s tracks and vias.
pub fn fill_solution_zones(
    board: &Board,
    solution: &RoutingSolution,
) -> Result<PourResult, PourError> {
    fill_zones(board, &solution.tracks, &solution.vias)
}

/// Returns `true` when executing inside a multi-threaded caller-provided Rayon thread pool.
///
/// Always returns `false` under `--serial` (`jobs == Some(1)`) or standalone calls, so `pcb-pour`
/// never initializes Rayon's global thread pool.
#[cfg(feature = "parallel")]
#[inline]
pub(crate) fn use_caller_rayon_pool() -> bool {
    rayon::current_thread_index().is_some() && rayon::current_num_threads() > 1
}

/// Returns `true` when `work_items > 1` and executing inside a multi-threaded caller-provided
/// Rayon thread pool.
#[cfg(feature = "parallel")]
#[inline]
pub(crate) fn should_parallelize(work_items: usize) -> bool {
    work_items > 1 && use_caller_rayon_pool()
}

/// Maps `items` in parallel when executing inside a caller-provided multi-threaded Rayon pool
/// with `feature = "parallel"`, or serially otherwise.
pub(crate) fn par_map<T, U, F>(items: &[T], f: F) -> Vec<U>
where
    T: Sync,
    U: Send,
    F: Fn(&T) -> U + Sync,
{
    #[cfg(feature = "parallel")]
    if should_parallelize(items.len()) {
        use rayon::prelude::*;
        return items.par_iter().map(&f).collect();
    }
    items.iter().map(f).collect()
}

/// Filter-maps `items` in parallel when executing inside a caller-provided multi-threaded Rayon
/// pool with `feature = "parallel"`, or serially otherwise.
pub(crate) fn par_filter_map<T, U, F>(items: &[T], f: F) -> Vec<U>
where
    T: Sync,
    U: Send,
    F: Fn(&T) -> Option<U> + Sync,
{
    #[cfg(feature = "parallel")]
    if should_parallelize(items.len()) {
        use rayon::prelude::*;
        return items.par_iter().filter_map(&f).collect();
    }
    items.iter().filter_map(f).collect()
}

/// Fallibly maps `items` in parallel when executing inside a caller-provided multi-threaded Rayon
/// pool with `feature = "parallel"`, or serially otherwise.
///
/// Always returns the lowest-index `Err` deterministically regardless of Rayon scheduling.
pub(crate) fn par_try_map<T, U, E, F>(items: &[T], f: F) -> Result<Vec<U>, E>
where
    T: Sync,
    U: Send,
    E: Send,
    F: Fn(&T) -> Result<U, E> + Sync,
{
    #[cfg(feature = "parallel")]
    if should_parallelize(items.len()) {
        use rayon::prelude::*;
        let results: Vec<Result<U, E>> = items.par_iter().map(&f).collect();
        return results.into_iter().collect();
    }
    items.iter().map(f).collect()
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
        use std::error::Error as _;

        let e1 = PourError::CoordinateOutOfRange {
            context: "pad 0".to_string(),
        };
        assert_eq!(
            e1.to_string(),
            "coordinate exceeds i_overlay safe i64 range (±2^62 nm): pad 0"
        );
        assert!(e1.source().is_none());

        let e2 = PourError::InvalidLayer { layer: LayerId(7) };
        assert_eq!(
            e2.to_string(),
            format!("zone outline references unknown layer {}", LayerId(7))
        );
        assert!(e2.source().is_none());

        let e3 = PourError::InvalidZoneOutline {
            zone_index: 3,
            reason: "bad".to_string(),
        };
        assert_eq!(e3.to_string(), "invalid zone outline #3: bad");
        assert!(e3.source().is_none());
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
            min_resolved_spokes: None,
        });
        let sol = RoutingSolution::default();
        let res = fill_solution_zones(&board, &sol).unwrap();
        assert_eq!(res.zones.len(), 1);
        assert!(res.dead_copper.is_empty());
    }

    #[cfg(feature = "parallel")]
    #[test]
    fn use_caller_rayon_pool_respects_caller_pool_and_serial_mode() {
        use std::num::NonZeroUsize;

        // Standalone execution outside any Rayon pool must return false without touching
        // Rayon's global thread pool.
        assert!(!use_caller_rayon_pool());
        assert!(!should_parallelize(0));
        assert!(!should_parallelize(1));
        assert!(!should_parallelize(2));
        assert!(!should_parallelize(4));

        // `Some(1)` runs on the caller thread -> false.
        assert!(!pcb_harness::with_thread_pool(
            NonZeroUsize::new(1),
            use_caller_rayon_pool
        ));
        assert!(!pcb_harness::with_thread_pool(NonZeroUsize::new(1), || {
            should_parallelize(4)
        }));

        // Explicit 1-thread Rayon pool -> current_num_threads() == 1 -> false.
        let one_thread_pool = rayon::ThreadPoolBuilder::new()
            .num_threads(1)
            .build()
            .expect("build 1-thread pool");
        assert!(!one_thread_pool.install(use_caller_rayon_pool));
        assert!(!one_thread_pool.install(|| should_parallelize(4)));

        // Multi-threaded caller pool -> true iff work_items > 1.
        assert!(pcb_harness::with_thread_pool(
            NonZeroUsize::new(2),
            use_caller_rayon_pool
        ));
        pcb_harness::with_thread_pool(NonZeroUsize::new(2), || {
            assert!(!should_parallelize(0));
            assert!(!should_parallelize(1));
            assert!(should_parallelize(2));
            assert!(should_parallelize(3));
        });
    }

    #[test]
    fn multi_layer_fill_and_dead_copper_pruning_produce_deterministic_results() {
        let mut b =
            Board::builder("multi_layer_pour", Rect::from_mm(0.0, 0.0, 20.0, 12.0)).layers(2);
        let gnd = b.add_net("GND");
        let sig = b.add_net("SIG");
        b.add_smd_circle_pad(
            "U1.1",
            Point::mm(4.0, 6.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(gnd),
        );
        b.add_smd_circle_pad(
            "U2.1",
            Point::mm(4.0, 6.0),
            Nm::from_mm(1.0),
            LayerId::BOTTOM,
            Some(gnd),
        );
        // Divider track on top splits the top GND zone into a live left half and dead right half.
        let mut board = b.build();
        let rect = Polygon::new(vec![
            Point::mm(1.0, 1.0),
            Point::mm(19.0, 1.0),
            Point::mm(19.0, 11.0),
            Point::mm(1.0, 11.0),
        ]);
        for layer in [LayerId::TOP, LayerId::BOTTOM] {
            board.zones.push(ZoneOutline {
                net: gnd,
                layer,
                outline: rect.clone(),
                priority: 0,
                clearance: Nm::from_mm(0.3),
                pad_connection: PadConnection::Solid,
                min_thickness: Nm::from_mm(0.1),
                thermal_gap: Nm::from_mm(0.2),
                thermal_bridge_width: Nm::from_mm(0.3),
                island_removal: IslandRemoval::Always,
                min_resolved_spokes: None,
            });
        }
        let tracks = vec![pcb_core::Track {
            start: Point::mm(10.0, 0.5),
            end: Point::mm(10.0, 11.5),
            width: Nm::from_mm(1.0),
            layer: LayerId::TOP,
            net: sig,
        }];

        let serial = fill_zones(&board, &tracks, &[]).unwrap();
        assert_eq!(serial.zones.len(), 2);
        assert_eq!(serial.dead_copper.len(), 1);
        assert!(serial.dead_copper[0].pruned);
        assert_eq!(serial.dead_copper[0].layer, LayerId::TOP);

        #[cfg(feature = "parallel")]
        {
            use std::num::NonZeroUsize;

            let parallel = pcb_harness::with_thread_pool(NonZeroUsize::new(2), || {
                fill_zones(&board, &tracks, &[]).unwrap()
            });
            assert_eq!(serial, parallel);
        }
    }

    #[test]
    fn par_try_map_returns_lowest_index_error_deterministically() {
        let items: Vec<usize> = (0..8).collect();

        // Serial Ok path preserves input index order.
        let ok_serial: Result<Vec<usize>, usize> = par_try_map(&items, |&i| Ok(i * 10));
        assert_eq!(ok_serial, Ok(vec![0, 10, 20, 30, 40, 50, 60, 70]));

        // Serial Err path returns the lowest failing index.
        let err_serial: Result<Vec<usize>, usize> =
            par_try_map(&items, |&i| if i == 2 || i == 5 { Err(i) } else { Ok(i) });
        assert_eq!(err_serial, Err(2));

        #[cfg(feature = "parallel")]
        {
            use std::num::NonZeroUsize;
            use std::time::Duration;

            pcb_harness::with_thread_pool(NonZeroUsize::new(4), || {
                let ok_par: Result<Vec<usize>, usize> = par_try_map(&items, |&i| Ok(i * 10));
                assert_eq!(ok_par, Ok(vec![0, 10, 20, 30, 40, 50, 60, 70]));

                // Force higher-index failures (5, 7) to complete well before lower-index failure (2)
                // across repeated runs; `par_try_map` must always return `Err(2)`.
                for _ in 0..5 {
                    let err_par: Result<Vec<usize>, usize> = par_try_map(&items, |&i| match i {
                        2 => {
                            std::thread::sleep(Duration::from_millis(3));
                            Err(2)
                        }
                        5 | 7 => Err(i),
                        _ => Ok(i),
                    });
                    assert_eq!(err_par, Err(2));
                }
            });
        }
    }
}
