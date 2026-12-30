//! Design Rule Checking (DRC) and electrical connectivity verification for PCB routing solutions.

#![warn(missing_docs)]

mod checks;
/// Electrical connectivity verification across pads, tracks, vias, and **Filled Copper Zones**.
pub mod connectivity;
mod spatial;
mod zones;

use rustc_hash::FxHashSet;

use pcb_core::spatial::{AabbEntry, AabbTree, IndexedFilledPolygon, IndexedPolygon};
use pcb_core::{Board, FilledZoneKind, LayerId, NetId, Nm, Point, Rect, RoutingSolution};

pub use crate::connectivity::classify_stitching_vias;
use crate::connectivity::{
    check_connectivity_and_dead_copper_with_index, classify_stitching_vias_with_index,
};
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
    pub(crate) outline_indexed: Option<IndexedPolygon<'a>>,
    pub(crate) cutout_indexed: Vec<IndexedPolygon<'a>>,
}

/// Per-layer spatial indices built during track/via/pad checks and reused by filled-zone checks.
pub(crate) struct LayerFeatureTrees {
    pub(crate) track_trees: Vec<AabbTree>,
    pub(crate) pad_trees: Vec<AabbTree>,
    pub(crate) via_trees: Vec<AabbTree>,
}

/// Severity level of a [`DrcViolation`].
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Hash)]
pub enum Severity {
    /// Hard DRC or connectivity failure that causes [`DrcReport::is_clean`] to return `false`.
    #[default]
    Error,
    /// Advisory diagnostic that does not fail [`DrcReport::is_clean`].
    Warning,
}

/// Classification of a single DRC or connectivity diagnostic.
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
    /// Mechanical **Drill Overlap** between two same-net drilled barrels with intersecting vertical spans.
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
    /// Isolated poured **Filled Copper Zone** island (**Dead Copper**) with no electrical path to
    /// any same-net pad.
    DeadCopperIsland {
        /// Electrical net of the dead copper island.
        net: NetId,
        /// Copper layer of the dead copper island.
        layer: LayerId,
        /// Label identifying the offending zone island.
        item: String,
        /// Net copper area (`outer \ union(holes)`) in `nm²`.
        area_nm2: u128,
    },
    /// Advisory warning for a non-poured-net track routed on a `LayerRole::Power` layer.
    LayerRoleViolation {
        /// **Power Layer** where the foreign track was routed.
        layer: LayerId,
        /// Electrical net of the foreign track.
        net: NetId,
        /// Label identifying the offending track.
        item: String,
    },
}

/// A single DRC diagnostic anchored at a geometric `location` for SVG callouts.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DrcViolation {
    /// Whether this diagnostic is a hard [`Severity::Error`] or an advisory [`Severity::Warning`].
    pub severity: Severity,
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
    /// Routed track centerline length on non-poured (signal) nets in millimeters.
    pub signal_wirelength_mm: f64,
    /// Routed track centerline length on poured nets in millimeters.
    pub poured_net_wirelength_mm: f64,
    /// Total centerline length (in mm) of emitted tracks narrower than their net's **Routing Target**
    /// (`track.width < board.effective_trace_width(track.net)`).
    pub under_target_wirelength_mm: f64,
    /// Number of emitted track segments narrower than their net's **Routing Target**
    /// (`track.width < board.effective_trace_width(track.net)`).
    pub under_target_track_count: usize,
    /// Length-weighted percentage (`0.0..=100.0`) of emitted track length on wide nets
    /// (`board.effective_trace_width(net) > board.rules.trace_width`) routed at or above their
    /// **Routing Target** (`None` when there are no wide nets or zero emitted track length on them).
    pub wide_net_target_compliance_pct: Option<f64>,
    /// Number of routed track segments.
    pub track_count: usize,
    /// Total number of routed vias (`signal_via_count + stitching_via_count`).
    pub via_count: usize,
    /// Number of signal / fanout vias (vias not classified as **Stitching Vias**).
    pub signal_via_count: usize,
    /// Number of **Stitching Vias** classified geometrically by [`classify_stitching_vias`].
    pub stitching_via_count: usize,
    /// Number of **Filled Copper Zones** in the solution.
    pub zone_count: usize,
    /// Number of **Dead Copper** islands detected (both `Error` and `Warning`).
    pub dead_copper_islands: usize,
    /// Number of advisory `Severity::Warning` diagnostics in the DRC report.
    pub drc_warnings: usize,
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
    /// All geometric DRC, rule, connectivity, and advisory diagnostics found.
    pub violations: Vec<DrcViolation>,
    /// Unconnected net links `(net, p1, p2)` suitable for SVG ratsnest display.
    pub ratsnest: Vec<(NetId, Point, Point)>,
    /// Summary wirelength, via, zone, and net completion metrics.
    pub metrics: RouteMetrics,
}

impl DrcReport {
    /// Returns `true` when zero [`Severity::Error`] violations were reported.
    pub fn is_clean(&self) -> bool {
        self.error_count() == 0
    }

    /// Number of hard [`Severity::Error`] violations in this report.
    pub fn error_count(&self) -> usize {
        self.violations
            .iter()
            .filter(|v| v.severity == Severity::Error)
            .count()
    }

    /// Number of advisory [`Severity::Warning`] diagnostics in this report.
    pub fn warning_count(&self) -> usize {
        self.violations
            .iter()
            .filter(|v| v.severity == Severity::Warning)
            .count()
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
        .map(|t| Rect::new(t.start, t.end).expand(t.width.half_ceil()))
        .collect();
    let via_bboxes: Vec<Rect> = solution
        .vias
        .iter()
        .map(|v| {
            let size = v.diameter.max(v.drill);
            Rect::from_center_size(v.position, size, size)
        })
        .collect();

    // Build IndexedFilledPolygons for all valid-layer filled-zone islands (>= 3 outer vertices)
    // once, shared across zone DRC phases, electrical connectivity, dead-copper, and stitching-via
    // classification.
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
            let indexed = IndexedFilledPolygon::new(poly);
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

    let needs_board_margin_index =
        !solution.tracks.is_empty() || !solution.vias.is_empty() || !solution.zones.is_empty();
    let outline_indexed = if needs_board_margin_index {
        board.outline_polygon.as_ref().map(IndexedPolygon::new)
    } else {
        None
    };
    let cutout_indexed = if needs_board_margin_index {
        board.cutouts.iter().map(IndexedPolygon::new).collect()
    } else {
        Vec::new()
    };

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
        outline_indexed,
        cutout_indexed,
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

    // 8. Electrical connectivity, ratsnest, and Dead Copper island detection.
    let (conn, dead_islands) = check_connectivity_and_dead_copper_with_index(
        board,
        solution,
        &ctx.net_index,
        Some(&indexed_zones),
    );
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
                severity: Severity::Error,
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

    let dead_copper_islands = dead_islands.len();
    for island in dead_islands {
        let label = format!(
            "zone#{}[{}]({})",
            island.zone_idx, island.poly_idx, island.net
        );
        let area_mm2 = island.area_nm2 as f64 / 1e12;
        violations.push(DrcViolation {
            severity: island.severity,
            kind: ViolationKind::DeadCopperIsland {
                net: island.net,
                layer: island.layer,
                item: label.clone(),
                area_nm2: island.area_nm2,
            },
            location: island.location,
            message: format!(
                "{label} on {} is dead copper ({area_mm2:.3} mm^2, no path to any same-net pad)",
                island.layer
            ),
        });
    }

    // 9. Poured-board metrics breakdown (wirelength split + geometric Stitching Via classification).
    let mut poured_nets: FxHashSet<NetId> = FxHashSet::default();
    for zo in &board.zones {
        poured_nets.insert(zo.net);
    }
    for fz in &solution.zones {
        if fz.kind == FilledZoneKind::Pour {
            poured_nets.insert(fz.net);
        }
    }

    let mut signal_wirelength_mm = 0.0;
    let mut poured_net_wirelength_mm = 0.0;
    let mut under_target_wirelength_mm = 0.0;
    let mut under_target_track_count = 0usize;
    let mut wide_net_total_mm = 0.0;
    let mut wide_net_compliant_mm = 0.0;
    let default_target_width = board.rules.trace_width;
    for track in &solution.tracks {
        let len_mm = track.length_nm() / 1_000_000.0;
        if poured_nets.contains(&track.net) {
            poured_net_wirelength_mm += len_mm;
        } else {
            signal_wirelength_mm += len_mm;
        }
        let target_width = ctx.net_index.target_trace_width(track.net);
        let is_under_target = track.width < target_width;
        if is_under_target {
            under_target_wirelength_mm += len_mm;
            under_target_track_count += 1;
        }
        if target_width > default_target_width {
            wide_net_total_mm += len_mm;
            if !is_under_target {
                wide_net_compliant_mm += len_mm;
            }
        }
    }
    let total_wirelength_mm = signal_wirelength_mm + poured_net_wirelength_mm;
    let wide_net_target_compliance_pct = (wide_net_total_mm > 0.0)
        .then(|| (100.0 * wide_net_compliant_mm / wide_net_total_mm).clamp(0.0, 100.0));

    let stitching_flags =
        classify_stitching_vias_with_index(board, solution, &ctx.net_index, Some(&indexed_zones));
    let stitching_via_count = stitching_flags.iter().filter(|&&is_s| is_s).count();
    let signal_via_count = solution.vias.len().saturating_sub(stitching_via_count);
    let drc_warnings = violations
        .iter()
        .filter(|v| v.severity == Severity::Warning)
        .count();

    DrcReport {
        violations,
        ratsnest,
        metrics: RouteMetrics {
            total_wirelength_mm,
            signal_wirelength_mm,
            poured_net_wirelength_mm,
            under_target_wirelength_mm,
            under_target_track_count,
            wide_net_target_compliance_pct,
            track_count: solution.tracks.len(),
            via_count: solution.vias.len(),
            signal_via_count,
            stitching_via_count,
            zone_count: solution.zones.len(),
            dead_copper_islands,
            drc_warnings,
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
