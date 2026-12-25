//! Design Rule Checking (DRC) and electrical connectivity verification for PCB routing solutions.

#![warn(missing_docs)]

mod checks;
/// Electrical connectivity verification across pads, tracks, vias, and **Filled Copper Zones**.
pub mod connectivity;
mod spatial;
mod zones;

use pcb_core::spatial::{AabbEntry, AabbTree, IndexedPolygon};
use pcb_core::{Board, LayerId, NetId, Nm, Point, Rect, RoutingSolution};

use crate::connectivity::check_connectivity_with_index;
use crate::spatial::{IndexedZonePoly, NetIndex};

/// Tolerance (in nanometers) below which a floating-point clearance shortfall is
/// treated as exact touch / passing rather than a rounding artifact.
pub(crate) const CLEARANCE_EPS_NM: f64 = 1.0;

/// 10 nm eroded-interior penetration threshold for filled copper zone keepout checks (ADR-0002).
pub(crate) const ZONE_KEEPOUT_EPS_NM: f64 = 10.0;

/// Sentinel slot value in the `LayerId -> dense slot` lookup table for invalid layers.
pub(crate) const INVALID_LAYER_SLOT: u16 = u16::MAX;

/// Shared board/solution context and precomputed geometry indices used across DRC phases.
pub(crate) struct DrcContext<'a> {
    pub(crate) board: &'a Board,
    pub(crate) solution: &'a RoutingSolution,
    pub(crate) net_index: NetIndex,
    pub(crate) valid_layers: Vec<LayerId>,
    pub(crate) layer_slot_by_id: [u16; 256],
    pub(crate) pad_bboxes: Vec<Rect>,
    pub(crate) track_bboxes: Vec<Rect>,
    pub(crate) via_bboxes: Vec<Rect>,
    pub(crate) keepout_trees: Vec<AabbTree>,
    pub(crate) keepout_tree_all: AabbTree,
}

/// Per-layer spatial indices built during track/via/pad checks and reused by filled-zone checks.
pub(crate) struct LayerFeatureTrees {
    pub(crate) track_trees: Vec<AabbTree>,
    pub(crate) pad_trees: Vec<AabbTree>,
    pub(crate) via_trees: Vec<AabbTree>,
}

/// Classification of a single DRC or connectivity failure.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ViolationKind {
    /// Copper-to-copper **Edge-to-Edge Clearance** shortfall between different nets (or unconnected pads).
    Clearance {
        /// Measured **Edge-to-Edge Clearance** in nanometers.
        actual_nm: i64,
        /// Required **Edge-to-Edge Clearance** in nanometers.
        required_nm: i64,
        /// Copper layer where the clearance violation occurs.
        layer: LayerId,
        /// Label identifying the first copper feature.
        item_a: String,
        /// Label identifying the second copper feature.
        item_b: String,
    },
    /// Copper feature intruding into a restricted **Keepout** region.
    Keepout {
        /// Copper layer where the **Keepout** is violated.
        layer: LayerId,
        /// Name of the violated **Keepout**.
        keepout: String,
        /// Label identifying the violating copper feature.
        item: String,
    },
    /// Copper feature violating the required **Signed Board Margin** to the board edge or cutouts.
    BoardEdge {
        /// Measured **Signed Board Margin** in nanometers.
        actual_nm: i64,
        /// Required minimum **Signed Board Margin** in nanometers.
        required_nm: i64,
        /// Copper layer of the violating feature.
        layer: LayerId,
        /// Label identifying the violating copper feature.
        item: String,
    },
    /// Track width narrower than the net's effective **DRC Floor** minimum trace width.
    TrackWidthTooSmall {
        /// Actual track width in nanometers.
        actual_nm: i64,
        /// Required minimum track width in nanometers.
        required_nm: i64,
        /// Copper layer of the violating track.
        layer: LayerId,
        /// Label identifying the violating track.
        item: String,
    },
    /// Track, via, or zone referencing a copper layer not present in the board stackup.
    InvalidLayer {
        /// Unknown layer identifier.
        layer: LayerId,
        /// Label identifying the offending feature.
        item: String,
    },
    /// Via overlapping a same-net **Surface-Mount Pad (SMD)** when `allow_via_in_pad` is `false`.
    ViaInPad {
        /// Shared copper layer where the overlap occurs.
        layer: LayerId,
        /// Name of the overlapped SMD pad.
        pad: String,
        /// Label identifying the violating via.
        via: String,
    },
    /// Via violating diameter, drill, annular ring, or **Via Span** rules.
    ViaGeometry {
        /// Label identifying the violating via.
        item: String,
        /// Explanation of the violated via rule.
        reason: String,
    },
    /// Mechanical **Drill Overlap** between two drilled barrels with intersecting vertical spans.
    DrillOverlap {
        /// Label identifying the first drilled feature.
        item_a: String,
        /// Label identifying the second drilled feature.
        item_b: String,
        /// Measured **Centerline Distance** in nanometers.
        actual_nm: i64,
        /// Required minimum drill centerline separation in nanometers.
        required_nm: i64,
    },
    /// Net whose pads are split into multiple electrically disconnected components.
    UnconnectedNet {
        /// Identifier of the disconnected net.
        net: NetId,
        /// Name of the disconnected net.
        net_name: String,
        /// Number of missing MST links required to join all pad components.
        missing_connections: usize,
    },
}

/// A single DRC violation anchored at a geometric `location` for SVG callouts.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DrcViolation {
    /// Structured violation category and measured parameters.
    pub kind: ViolationKind,
    /// Representative board coordinate for highlighting the violation in SVG output.
    pub location: Point,
    /// Human-readable diagnostic summary.
    pub message: String,
}

/// Quantitative routing quality metrics computed independently of any router.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct RouteMetrics {
    /// Total routed track centerline length in millimeters.
    pub total_wirelength_mm: f64,
    /// Number of routed track segments.
    pub track_count: usize,
    /// Number of routed vias.
    pub via_count: usize,
    /// Number of multi-pad nets that are fully electrically connected.
    pub routed_nets: usize,
    /// Total number of multi-pad nets requiring routing.
    pub total_nets: usize,
}

impl RouteMetrics {
    /// Fraction of multi-pad nets that are fully electrically connected (`1.0` when `total_nets == 0`).
    pub fn completion_ratio(&self) -> f64 {
        if self.total_nets == 0 {
            1.0
        } else {
            self.routed_nets as f64 / self.total_nets as f64
        }
    }
}

/// Complete independent verification report for a `RoutingSolution` on a `Board`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DrcReport {
    /// All geometric DRC, rule, and connectivity violations found.
    pub violations: Vec<DrcViolation>,
    /// Unconnected net links `(net, p1, p2)` suitable for SVG ratsnest display.
    pub ratsnest: Vec<(NetId, Point, Point)>,
    /// Summary wirelength, via, and net completion metrics.
    pub metrics: RouteMetrics,
}

impl DrcReport {
    /// Returns `true` when zero DRC or connectivity violations were reported.
    pub fn is_clean(&self) -> bool {
        self.violations.is_empty()
    }
}

/// Run full geometric DRC, board-edge, keepout, width, and electrical connectivity checks.
///
/// # Examples
///
/// ```
/// use pcb_core::{Board, LayerId, Nm, Point, Rect, RoutingSolution, Track};
/// use pcb_drc::check_drc;
///
/// let mut builder = Board::builder("single_net", Rect::from_mm(0.0, 0.0, 20.0, 10.0));
/// let n1 = builder.add_net("SIG1");
/// builder.add_smd_circle_pad(
///     "P1",
///     Point::mm(3.0, 5.0),
///     Nm::from_mm(1.0),
///     LayerId::TOP,
///     Some(n1),
/// );
/// builder.add_smd_circle_pad(
///     "P2",
///     Point::mm(17.0, 5.0),
///     Nm::from_mm(1.0),
///     LayerId::TOP,
///     Some(n1),
/// );
/// let board = builder.build();
///
/// let solution = RoutingSolution {
///     tracks: vec![Track {
///         net: n1,
///         layer: LayerId::TOP,
///         start: Point::mm(3.0, 5.0),
///         end: Point::mm(17.0, 5.0),
///         width: board.rules.trace_width,
///     }],
///     vias: vec![],
///     zones: vec![],
/// };
///
/// let report = check_drc(&board, &solution);
/// assert!(report.is_clean());
/// assert_eq!(report.metrics.routed_nets, 1);
/// ```
pub fn check_drc(board: &Board, solution: &RoutingSolution) -> DrcReport {
    let mut violations = Vec::new();
    let net_index = NetIndex::new(board);
    let valid_layers: Vec<LayerId> = board.layers.iter().map(|l| l.id).collect();
    let layer_count = valid_layers.len();

    let mut layer_slot_by_id = [INVALID_LAYER_SLOT; 256];
    for (idx, &lid) in valid_layers.iter().enumerate() {
        let slot = lid.0 as usize;
        if layer_slot_by_id[slot] == INVALID_LAYER_SLOT {
            layer_slot_by_id[slot] = idx as u16;
        }
    }

    let pad_bboxes: Vec<Rect> = board
        .pads
        .iter()
        .map(|p| {
            let bb = p.bbox();
            if let Some(drill) = p.drill {
                let drill_bb = Rect::from_center_size(p.position, drill, drill);
                Rect {
                    min: Point::new(bb.min.x.min(drill_bb.min.x), bb.min.y.min(drill_bb.min.y)),
                    max: Point::new(bb.max.x.max(drill_bb.max.x), bb.max.y.max(drill_bb.max.y)),
                }
            } else {
                bb
            }
        })
        .collect();
    let track_bboxes: Vec<Rect> = solution
        .tracks
        .iter()
        .map(|t| Rect::new(t.start, t.end).expand(Nm(t.width.half().0 + 1)))
        .collect();
    let via_bboxes: Vec<Rect> = solution
        .vias
        .iter()
        .map(|v| {
            let size = v.diameter.max(v.drill);
            Rect::from_center_size(v.position, size, size)
        })
        .collect();

    // Build IndexedPolygons for all valid-layer filled-zone islands (>= 3 vertices) once,
    // shared across zone DRC phases and electrical connectivity.
    let mut zone_layer_slots: Vec<u16> = vec![INVALID_LAYER_SLOT; solution.zones.len()];
    let mut indexed_zones: Vec<IndexedZonePoly<'_>> = Vec::new();
    let mut zone_poly_ranges: Vec<(usize, usize)> = vec![(0, 0); solution.zones.len()];
    for (zi, zone) in solution.zones.iter().enumerate() {
        let l_slot = layer_slot_by_id[zone.layer.0 as usize];
        if l_slot == INVALID_LAYER_SLOT {
            continue;
        }
        zone_layer_slots[zi] = l_slot;
        let start = indexed_zones.len();
        for (pi, poly) in zone.polygons.iter().enumerate() {
            if !poly.is_valid() {
                continue;
            }
            let indexed = IndexedPolygon::new(&poly.outer);
            let Some(bbox) = indexed.bbox() else {
                continue;
            };
            indexed_zones.push(IndexedZonePoly {
                zone_idx: zi,
                poly_idx: pi,
                net: zone.net,
                layer: zone.layer,
                layer_slot: l_slot,
                kind: zone.kind,
                clearance: zone.clearance,
                indexed,
                bbox,
            });
        }
        zone_poly_ranges[zi] = (start, indexed_zones.len());
    }

    // Keepout BVHs store exact `ko.rect.expand(Nm(1))`, queried with unexpanded track/via copper bboxes.
    let mut keepout_entries_by_layer: Vec<Vec<AabbEntry>> = vec![Vec::new(); layer_count];
    let mut keepout_entries_all: Vec<AabbEntry> = Vec::with_capacity(board.keepouts.len());
    for (ki, ko) in board.keepouts.iter().enumerate() {
        let entry = AabbEntry {
            bbox: ko.rect.expand(Nm(1)),
            index: ki as u32,
        };
        keepout_entries_all.push(entry);
        for (l_idx, &lid) in valid_layers.iter().enumerate() {
            if ko.layers.contains(lid) {
                keepout_entries_by_layer[l_idx].push(entry);
            }
        }
    }
    let keepout_trees: Vec<AabbTree> = keepout_entries_by_layer
        .into_iter()
        .map(AabbTree::build)
        .collect();
    let keepout_tree_all = AabbTree::build(keepout_entries_all);

    let ctx = DrcContext {
        board,
        solution,
        net_index,
        valid_layers,
        layer_slot_by_id,
        pad_bboxes,
        track_bboxes,
        via_bboxes,
        keepout_trees,
        keepout_tree_all,
    };

    let feature_trees = checks::check_tracks_vias_and_pads(&ctx, &mut violations);
    zones::check_filled_zones(
        &ctx,
        &feature_trees,
        &indexed_zones,
        &zone_layer_slots,
        &zone_poly_ranges,
        &mut violations,
    );

    // 8. Electrical connectivity check & ratsnest generation (reusing pre-indexed zone polygons).
    let conn = check_connectivity_with_index(board, solution, &ctx.net_index, Some(&indexed_zones));
    let mut ratsnest = Vec::new();
    let mut routed_nets = 0usize;
    let total_nets = conn.len();

    for nc in conn {
        if nc.is_connected() {
            routed_nets += 1;
        } else {
            let missing = nc.missing_links.len();
            let first_pt = nc.missing_links[0].0;
            for (p1, p2) in nc.missing_links {
                ratsnest.push((nc.net, p1, p2));
            }
            violations.push(DrcViolation {
                kind: ViolationKind::UnconnectedNet {
                    net: nc.net,
                    net_name: nc.net_name.clone(),
                    missing_connections: missing,
                },
                location: first_pt,
                message: format!(
                    "net '{}' ({}) has {missing} missing connection(s)",
                    nc.net_name, nc.net
                ),
            });
        }
    }

    let total_wirelength_mm = solution
        .tracks
        .iter()
        .map(|t| t.length_nm() / 1_000_000.0)
        .sum();

    DrcReport {
        violations,
        ratsnest,
        metrics: RouteMetrics {
            total_wirelength_mm,
            track_count: solution.tracks.len(),
            via_count: solution.vias.len(),
            routed_nets,
            total_nets,
        },
    }
}

#[inline]
pub(crate) fn flush_sorted_violations(
    item_violations: &mut Vec<(u32, DrcViolation)>,
    out: &mut Vec<DrcViolation>,
) {
    if item_violations.len() > 1 {
        item_violations.sort_unstable_by_key(|(idx, _)| *idx);
    }
    for (_, v) in item_violations.drain(..) {
        out.push(v);
    }
}
