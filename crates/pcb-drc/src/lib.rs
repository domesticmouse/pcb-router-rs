//! Design Rule Checking (DRC) and electrical connectivity verification for PCB routing solutions.

#![warn(missing_docs)]

mod checks;
/// Electrical connectivity verification across pads, tracks, vias, and **Filled Copper Zones**.
pub mod connectivity;
mod diff_pair;
mod emc_metrics;
mod spatial;
mod zones;

use rustc_hash::FxHashSet;

use pcb_core::spatial::{AabbEntry, AabbTree, IndexedFilledPolygon, IndexedPolygon};
use pcb_core::{
    Board, CopperGraphicShape, DiffPairId, FilledZoneKind, LayerId, NetId, Nm, Point, Rect,
    RoutingSolution,
};

pub use crate::connectivity::classify_stitching_vias;
use crate::connectivity::{
    check_connectivity_and_dead_copper_with_index, check_dangling_tracks_and_vias,
    classify_stitching_vias_with_index,
};
use crate::spatial::{IndexedZonePoly, NetIndex};

/// Tolerance (in nanometers) below which a floating-point clearance shortfall is
/// treated as exact touch / passing rather than a rounding artifact.
pub(crate) const CLEARANCE_EPS_NM: f64 = -pcb_core::legality::DRC_TOLERANCE_NM;

/// Returns `true` when `actual_nm` falls below `required_nm` by more than [`CLEARANCE_EPS_NM`].
#[inline]
pub(crate) fn is_clearance_violation(actual_nm: f64, required_nm: f64) -> bool {
    pcb_core::legality::violates_clearance(
        actual_nm,
        required_nm,
        pcb_core::legality::DRC_TOLERANCE_NM,
    )
}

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
    pub(crate) copper_graphic_trees: Vec<AabbTree>,
    pub(crate) copper_graphic_indexed: Vec<Option<IndexedPolygon<'a>>>,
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

/// Classification of a [`ViolationKind::ViaInPad`] diagnostic (`VP-001`).
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub enum ViaInPadReason {
    /// Via placement inside this pad is disallowed by the board's [`pcb_core::ViaInPadPolicy`].
    PolicyDisallowed,
    /// Via is permitted under [`pcb_core::ViaInPadPolicy::AllowAll`] but risks solder wicking
    /// because it is not IPC-4761 VII filled-and-capped and is exposed on an outer layer.
    SolderWickingRisk,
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
    /// Via overlapping a same-net **Surface-Mount Pad (SMD)** violating [`pcb_core::ViaInPadPolicy`]
    /// or triggering a `VP-001` solder-wicking warning.
    ViaInPad {
        /// Shared copper layer where the overlap occurs.
        layer: LayerId,
        /// Name of the overlapped SMD pad.
        pad: String,
        /// Label identifying the violating via.
        via: String,
        /// Whether the diagnostic is a hard policy error or an advisory solder-wicking warning.
        reason: ViaInPadReason,
    },
    /// Via violating diameter, drill, annular ring, or **Via Span** rules.
    ViaGeometry {
        /// Label identifying the violating via.
        item: String,
        /// Explanation of the violated via rule.
        reason: String,
    },
    /// Mechanical **Drill Overlap** between two drilled barrels (same-net or different-net)
    /// with intersecting vertical spans whose **Centerline Distance** is smaller than the
    /// sum of their drill radii (negative **Hole-to-Hole Clearance**).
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
    /// **Hole-to-Copper Clearance** shortfall between a drilled barrel and foreign copper
    /// (different net or netless) on a shared spanned layer.
    HoleClearance {
        /// Measured **Hole-to-Copper Clearance** in nanometers.
        actual_nm: i64,
        /// Required minimum **Hole-to-Copper Clearance** in nanometers.
        required_nm: i64,
        /// Copper layer where the hole-to-copper clearance violation occurs.
        layer: LayerId,
        /// Label identifying the first feature.
        item_a: String,
        /// Label identifying the second feature.
        item_b: String,
    },
    /// **Hole-to-Hole Clearance** shortfall between two non-overlapping drilled barrels
    /// (same-net or different-net) with intersecting vertical spans (`0 <= actual_nm < required_nm`).
    HoleToHole {
        /// Measured edge-to-edge barrel separation in nanometers.
        actual_nm: i64,
        /// Required minimum **Hole-to-Hole Clearance** in nanometers.
        required_nm: i64,
        /// Label identifying the first drilled feature.
        item_a: String,
        /// Label identifying the second drilled feature.
        item_b: String,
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
    /// **Thermal Relief** pad resolved fewer spokes into a poured **Filled Copper Zone**
    /// than required by `min_resolved_spokes`.
    StarvedThermal {
        /// Copper layer of the poured zone.
        layer: LayerId,
        /// Electrical net of the pad and zone.
        net: NetId,
        /// Name of the starved pad.
        pad: String,
        /// Number of thermal relief spokes detected.
        resolved_spokes: u8,
        /// Minimum required number of thermal relief spokes.
        required_spokes: u8,
    },
    /// Signal track segment routed over a void or slot in its adjacent **Reference Plane**
    /// with no poured reference copper within `0.5 mm` (outside via **Anti-Pad** exemptions).
    ReferencePlaneVoid {
        /// Copper layer of the signal track.
        layer: LayerId,
        /// Adjacent **Reference Plane** layer lacking copper beneath the track.
        reference_layer: LayerId,
        /// Electrical net of the signal track.
        net: NetId,
        /// Label identifying the signal track.
        item: String,
    },
    /// Connected signal track segments transitioning between different poured nets across a
    /// **Split Plane** boundary on their adjacent **Reference Plane**.
    ReferencePlaneSplitCrossing {
        /// Copper layer of the signal track.
        layer: LayerId,
        /// Adjacent **Reference Plane** layer containing the **Split Plane** boundary.
        reference_layer: LayerId,
        /// Electrical net of the signal track.
        net: NetId,
        /// Poured reference-plane net on the first side of the split.
        ref_net_a: NetId,
        /// Poured reference-plane net on the second side of the split.
        ref_net_b: NetId,
        /// Label identifying the signal track at the crossing point.
        item: String,
    },
    /// Track segment with at least one unconnected endpoint lacking same-net copper contact.
    TrackDangling {
        /// Copper layer of the dangling track.
        layer: LayerId,
        /// Electrical net of the dangling track.
        net: NetId,
        /// Label identifying the dangling track.
        item: String,
    },
    /// Via with **Electrical Contact** to same-net copper on at most one copper layer.
    ViaDangling {
        /// Electrical net of the dangling via.
        net: NetId,
        /// Label identifying the dangling via.
        item: String,
        /// Number of distinct copper layers where the via has same-net **Electrical Contact**
        /// (`0` or `1`).
        connected_layers: usize,
    },
    /// Acute outward-pointing convex **Copper Sliver** wedge on a copper layer's unioned copper.
    CopperSliver {
        /// Copper layer where the **Copper Sliver** occurs.
        layer: LayerId,
        /// Apex angle of the sliver tip in millidegrees (`< 20_000` mdeg under KiCad 10 defaults).
        angle_mdeg: u32,
        /// Chord length across the sliver mouth (`|pt_after - pt_prior|`) in nanometers.
        chord_nm: i64,
    },
    /// **Differential Pair** parallel **Coupled Gap** outside an active `DiffPairGapRule`
    /// `[min - 500 nm, max + 500 nm]` range (ADR 0025).
    DiffPairGapOutOfRange {
        /// Identifier of the violating **Differential Pair**.
        pair_id: DiffPairId,
        /// Human-readable stem/name of the **Differential Pair**.
        pair_name: String,
        /// Name of the violated `DiffPairGapRule`.
        rule_name: String,
        /// Copper layer of the parallel segments.
        layer: LayerId,
        /// Measured edge-to-edge **Coupled Gap** in nanometers.
        actual_gap_nm: i64,
        /// Optional minimum allowed **Coupled Gap** in nanometers.
        min_nm: Option<i64>,
        /// Optional maximum allowed **Coupled Gap** in nanometers.
        max_nm: Option<i64>,
        /// Label identifying the positive-leg track.
        item_p: String,
        /// Label identifying the negative-leg track.
        item_n: String,
    },
    /// **Differential Pair** **Uncoupled Length** exceeding an active `DiffPairUncoupledRule::max`
    /// across its layer scope (ADR 0025).
    DiffPairUncoupledLength {
        /// Identifier of the violating **Differential Pair**.
        pair_id: DiffPairId,
        /// Human-readable stem/name of the **Differential Pair**.
        pair_name: String,
        /// Name of the violated `DiffPairUncoupledRule`.
        rule_name: String,
        /// Measured **Uncoupled Length** in nanometers.
        actual_uncoupled_nm: i64,
        /// Maximum allowed **Uncoupled Length** in nanometers.
        max_nm: i64,
    },
    /// Net **Effective Net Length** outside an active `LengthRule` `[min, max]` range (ADR 0025).
    LengthOutOfRange {
        /// Identifier of the violating net.
        net: NetId,
        /// Human-readable name of the violating net.
        net_name: String,
        /// Name of the violated `LengthRule`.
        rule_name: String,
        /// Measured **Effective Net Length** in nanometers.
        actual_length_nm: i64,
        /// Optional minimum allowed **Effective Net Length** in nanometers.
        min_nm: Option<i64>,
        /// Optional maximum allowed **Effective Net Length** in nanometers.
        max_nm: Option<i64>,
    },
    /// Net **Intra-Pair Skew** or **Group Skew** outside an active `SkewRule` `[min, max]` range
    /// relative to the longest routed net in scope (ADR 0025).
    SkewOutOfRange {
        /// Identifier of the violating net.
        net: NetId,
        /// Human-readable name of the violating net.
        net_name: String,
        /// Identifier of the longest reference net in scope (lowest `NetId` on ties).
        ref_net: NetId,
        /// Human-readable name of the reference net.
        ref_net_name: String,
        /// Name of the violated `SkewRule`.
        rule_name: String,
        /// Present when this violation came from `SkewScope::IntraPair`, `None` for `SkewScope::Group`.
        pair_id: Option<DiffPairId>,
        /// Non-negative skew magnitude (`ref_length_nm - actual_length_nm`) in nanometers.
        actual_skew_nm: i64,
        /// Measured **Effective Net Length** of `net` in nanometers.
        actual_length_nm: i64,
        /// Measured **Effective Net Length** of `ref_net` in nanometers.
        ref_length_nm: i64,
        /// Optional minimum allowed skew magnitude in nanometers (non-reference nets only).
        min_nm: Option<i64>,
        /// Optional maximum allowed skew magnitude in nanometers.
        max_nm: Option<i64>,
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
    /// Number of `ViolationKind::ReferencePlaneVoid` warnings after the same-net THT **Anti-Pad**
    /// exemption (`GP-001`).
    pub reference_plane_voids: usize,
    /// Minimum `(filled_area / outline_area).clamp(0.0, 1.0)` across all `(net, layer)` pairs
    /// declaring a positive-area **Zone Outline** in `board.zones`, excluding **Teardrops**
    /// (`GP-004`; `None` when no positive-area outlines are declared).
    pub min_zone_fill_ratio: Option<f64>,
    /// Cumulative same-layer parallel run length (in mm) across `Signal` and `Mixed` layers for
    /// distinct non-poured net pairs with `|u · v| >= 0.999` and **Edge-to-Edge Clearance**
    /// `< 1.25 * pair_clearance`, counting `(net_a, net_b, layer)` pairs with `>= 4.0 mm` overlap
    /// (`XT-001`).
    pub close_parallel_run_mm: f64,
    /// Percentage (`0.0..=100.0`) of qualifying signal **Through-Via** reference-plane transitions
    /// covered within `2.0 mm` **Centerline Distance** by a same-net **Through-Via** or
    /// **Through-Hole Pad (THT)** with live-pour **Electrical Contact** on both sides (`RP-001`;
    /// `None` when there are zero qualifying transitions).
    pub return_path_coverage_pct: Option<f64>,
    /// Minimum count of live-pour multi-layer **Through-Vias** (excluding **Through-Hole Pads
    /// (THT)**) across all nets declaring positive-area **Zone Outlines** on `>= 2` valid layers
    /// (`VS-001`; `None` when no net declares multi-layer **Zone Outlines**).
    pub min_poured_net_stitching_vias: Option<usize>,
    /// Maximum **Intra-Pair Skew** (in mm) across all declared **Differential Pairs** with routed
    /// tracks on both legs (`None` when inapplicable).
    pub max_intra_pair_skew_mm: Option<f64>,
    /// Minimum coupled percentage (`0.0..=100.0`) across all declared **Differential Pairs** with
    /// routed tracks on both legs (`None` when inapplicable).
    pub min_diff_pair_coupling_pct: Option<f64>,
    /// Maximum **Group Skew** (in mm) across all active (non-`Ignore`) `SkewScope::Group` rules
    /// with at least two routed nets (`None` when inapplicable).
    pub max_group_skew_mm: Option<f64>,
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

    let pad_bboxes: Vec<Rect> = board.pads.iter().map(pcb_core::Pad::total_bbox).collect();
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

    // Copper Graphic BVHs store raw (uninflated) copper bboxes per layer; polygon graphics are
    // pre-indexed into `IndexedPolygon` for fast narrowphase queries.
    let mut cg_entries_by_layer: Vec<Vec<AabbEntry>> = vec![Vec::new(); layer_count];
    let mut copper_graphic_indexed: Vec<Option<IndexedPolygon<'_>>> =
        Vec::with_capacity(board.copper_graphics.len());
    for (cgi, cg) in board.copper_graphics.iter().enumerate() {
        let indexed = match &cg.shape {
            CopperGraphicShape::Segment { .. } => None,
            CopperGraphicShape::Polygon(poly) => Some(IndexedPolygon::new(poly)),
        };
        copper_graphic_indexed.push(indexed);
        let slot = layer_slot_by_id[cg.layer.0 as usize];
        if slot != INVALID_LAYER_SLOT
            && let Some(bbox) = cg.bbox()
        {
            cg_entries_by_layer[slot as usize].push(AabbEntry {
                bbox,
                index: cgi as u32,
            });
        }
    }
    let copper_graphic_trees: Vec<AabbTree> = cg_entries_by_layer
        .into_iter()
        .map(AabbTree::build)
        .collect();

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
        copper_graphic_trees,
        copper_graphic_indexed,
        outline_indexed,
        cutout_indexed,
    };

    let feature_trees = checks::check_tracks_vias_and_pads(&ctx, &mut violations);
    let zone_trees = zones::check_filled_zones(
        &ctx,
        &feature_trees,
        &indexed_zones,
        &zone_layer_slots,
        &zone_poly_ranges,
        &mut violations,
    );
    check_dangling_tracks_and_vias(
        &ctx,
        &feature_trees,
        &indexed_zones,
        &zone_trees,
        &mut violations,
    );
    zones::check_copper_slivers(&ctx, &indexed_zones, &mut violations);

    // 7h. Differential pair coupling, gap, uncoupled length, net length, and skew checks (ADR 0025).
    let dp_metrics = diff_pair::check_diff_pairs_length_and_skew(
        &ctx,
        &feature_trees,
        &indexed_zones,
        &zone_trees,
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
    let emc =
        emc_metrics::compute_emc_quality_metrics(&ctx, &feature_trees, &indexed_zones, &violations);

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
            reference_plane_voids: emc.reference_plane_voids,
            min_zone_fill_ratio: emc.min_zone_fill_ratio,
            close_parallel_run_mm: emc.close_parallel_run_mm,
            return_path_coverage_pct: emc.return_path_coverage_pct,
            min_poured_net_stitching_vias: emc.min_poured_net_stitching_vias,
            max_intra_pair_skew_mm: dp_metrics.max_intra_pair_skew_mm,
            min_diff_pair_coupling_pct: dp_metrics.min_diff_pair_coupling_pct,
            max_group_skew_mm: dp_metrics.max_group_skew_mm,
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn clearance_violation_respects_epsilon_boundary() {
        // Exact boundary: actual + CLEARANCE_EPS_NM == required -> passing (false).
        assert!(!is_clearance_violation(100.0, 101.0));
        // Within epsilon (0.5 nm shortfall): actual + 1.0 > required -> passing (false).
        // Kills `+ -> -` (99.5 < 101.0) and `+ -> *` (100.5 * 1.0 < 101.0).
        assert!(!is_clearance_violation(100.5, 101.0));
        // Beyond epsilon (1.5 nm shortfall): actual + 1.0 < required -> violation (true).
        assert!(is_clearance_violation(99.5, 101.0));
        // Well above required -> passing (false).
        assert!(!is_clearance_violation(120.0, 101.0));
    }
}
