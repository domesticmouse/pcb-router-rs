//! Shared zero-dependency legality predicates and `O(1)` net-clearance index.
//!
//! Single source of truth for pairwise geometric design-rule evaluation shared between
//! `pcb-drc` (permissive `-1 nm` tolerance, full diagnostic witness reporting) and
//! `pcb-pour` (conservative `+16 nm` tolerance + optional `extra_clearance_nm`, early-exit
//! candidate legality checks).

use std::collections::HashMap;
use std::mem::size_of;

use crate::board::{
    Board, CopperGraphic, CopperGraphicShape, DrillShape, Keepout, Pad, ViaInPadPolicy,
};
use crate::distance::{
    point_to_copper_graphic_distance_nm, point_to_keepout_closest_nm, point_to_pad_closest_nm,
    point_to_pad_drill_closest_nm, point_to_segment_closest_nm,
    segment_to_copper_graphic_distance_nm, segment_to_keepout_closest_nm,
    segment_to_pad_closest_nm, segment_to_pad_drill_closest_nm, segment_to_segment_closest_nm,
    via_drill_to_pad_drill_separation_nm,
};
use crate::geom::{Point, Segment};
use crate::ids::{LayerId, NetId};
use crate::solution::{Track, Via};
use crate::units::Nm;

/// Permissive tolerance (in nanometers) used by `pcb-drc`: a floating-point clearance
/// shortfall of `<= 1.0 nm` is treated as passing rather than a rounding artifact.
pub const DRC_TOLERANCE_NM: f64 = -1.0;

/// Conservative tolerance (in nanometers) used by `pcb-pour`: newly placed tracks and vias
/// must clear exact DRC thresholds by at least `+16.0 nm` so floating-point rounding never
/// produces a hairline violation.
pub const POUR_TOLERANCE_NM: f64 = 16.0;

/// Signed tolerance and optional extra clearance parameters for pairwise legality checks.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct LegalityMargin {
    /// Signed tolerance added to required thresholds (`actual < required + tolerance_nm`).
    ///
    /// Use [`DRC_TOLERANCE_NM`] (`-1.0`) for permissive DRC verification and
    /// [`POUR_TOLERANCE_NM`] (`+16.0`) for conservative placement legality.
    pub tolerance_nm: f64,
    /// Optional non-negative extra clearance (in nm) added to copper, keepout, board-edge,
    /// and hole-to-copper checks (used by EMI stitching; `0` for standard DRC/routing).
    pub extra_clearance_nm: i64,
}

impl LegalityMargin {
    /// Standard permissive `pcb-drc` tolerance (`-1.0 nm`, no extra clearance).
    pub const DRC: Self = Self {
        tolerance_nm: DRC_TOLERANCE_NM,
        extra_clearance_nm: 0,
    };

    /// Conservative `pcb-pour` tolerance (`+16.0 nm`) with optional extra clearance (clamped `>= 0`).
    #[inline]
    pub const fn pour(extra_clearance_nm: i64) -> Self {
        Self {
            tolerance_nm: POUR_TOLERANCE_NM,
            extra_clearance_nm: if extra_clearance_nm > 0 {
                extra_clearance_nm
            } else {
                0
            },
        }
    }

    /// Construct a custom legality margin with `extra_clearance_nm` clamped to `>= 0`.
    #[inline]
    pub const fn new(tolerance_nm: f64, extra_clearance_nm: i64) -> Self {
        Self {
            tolerance_nm,
            extra_clearance_nm: if extra_clearance_nm > 0 {
                extra_clearance_nm
            } else {
                0
            },
        }
    }

    /// Non-negative extra clearance in nanometers as `f64`.
    #[inline]
    pub fn extra_f64(self) -> f64 {
        self.extra_clearance_nm.max(0) as f64
    }
}

/// Returns `true` when `actual_nm` violates `required_nm` under signed `tolerance_nm`
/// (`actual_nm < required_nm + tolerance_nm`).
#[inline]
pub fn violates_clearance(actual_nm: f64, required_nm: f64, tolerance_nm: f64) -> bool {
    actual_nm < required_nm + tolerance_nm
}

/// Fast `O(1)` lookup table for per-net clearances, trace widths, and net-slot indices.
///
/// Uses a zero-allocation dense 1-based fast path when `board.nets` is contiguous `1..=N`,
/// automatically falling back to a first-wins [`HashMap`] for sparse, 0-based, out-of-order,
/// or duplicate unvalidated `NetId`s.
pub struct NetClearanceIndex {
    slots: NetSlotMap,
    trace_widths: Vec<Nm>,
    target_trace_widths: Vec<Nm>,
    clearances: Vec<Nm>,
    base_trace_width: Nm,
    base_target_trace_width: Nm,
    /// BVH base floor (`board.rules.effective_min_clearance()`), guaranteeing
    /// `excess_clearance >= 0` even for named netclasses tighter than `rules.clearance`.
    base_clearance: Nm,
    /// Clearance for unconnected copper and nets without a per-net clearance override.
    default_clearance: Nm,
}

enum NetSlotMap {
    /// `board.nets[i].id == NetId((i + 1) as u32)` for all `i in 0..len`.
    DenseOneBased(usize),
    Sparse(HashMap<NetId, usize>),
}

impl NetClearanceIndex {
    /// Build a net clearance and trace-width index for `board`.
    pub fn new(board: &Board) -> Self {
        let base_trace_width = board.rules.effective_min_trace_width();
        let base_target_trace_width = board.rules.trace_width;
        let base_clearance = board.rules.effective_min_clearance();
        let default_clearance = board.rules.clearance.max(base_clearance);
        let n = board.nets.len();

        let is_dense = board
            .nets
            .iter()
            .enumerate()
            .all(|(i, net)| u32::try_from(i + 1).ok() == Some(net.id.0));

        let slots = if is_dense {
            NetSlotMap::DenseOneBased(n)
        } else {
            let mut map = HashMap::with_capacity(n);
            for (i, net) in board.nets.iter().enumerate() {
                // First-wins semantics matching `board.nets.iter().find(...)`.
                map.entry(net.id).or_insert(i);
            }
            NetSlotMap::Sparse(map)
        };

        let mut trace_widths = Vec::with_capacity(n);
        let mut target_trace_widths = Vec::with_capacity(n);
        let mut clearances = Vec::with_capacity(n);
        for net in &board.nets {
            trace_widths.push(board.effective_min_trace_width(net.id));
            target_trace_widths.push(net.trace_width.unwrap_or(base_target_trace_width));
            clearances.push(
                net.clearance
                    .unwrap_or(board.rules.clearance)
                    .max(base_clearance),
            );
        }

        Self {
            slots,
            trace_widths,
            target_trace_widths,
            clearances,
            base_trace_width,
            base_target_trace_width,
            base_clearance,
            default_clearance,
        }
    }

    /// Dense index into `board.nets` for `id`, or `None` if absent.
    #[inline]
    pub fn slot(&self, id: NetId) -> Option<usize> {
        match &self.slots {
            NetSlotMap::DenseOneBased(len) => {
                let idx = id.0.checked_sub(1)? as usize;
                (idx < *len).then_some(idx)
            }
            NetSlotMap::Sparse(map) => map.get(&id).copied(),
        }
    }

    /// Effective minimum **DRC Floor** trace width for `id`.
    #[inline]
    pub fn trace_width(&self, id: NetId) -> Nm {
        self.slot(id)
            .map_or(self.base_trace_width, |s| self.trace_widths[s])
    }

    /// Effective **Routing Target** trace width for `id`.
    #[inline]
    pub fn target_trace_width(&self, id: NetId) -> Nm {
        self.slot(id).map_or(self.base_target_trace_width, |s| {
            self.target_trace_widths[s]
        })
    }

    /// Effective clearance for `id` (or the default clearance for unconnected/unknown copper).
    #[inline]
    pub fn clearance(&self, id: Option<NetId>) -> Nm {
        id.and_then(|nid| self.slot(nid))
            .map_or(self.default_clearance, |s| self.clearances[s])
    }

    /// Maximum required clearance between two features on nets `a` and `b`.
    #[inline]
    pub fn effective_clearance(&self, a: Option<NetId>, b: Option<NetId>) -> Nm {
        self.clearance(a).max(self.clearance(b))
    }

    /// Excess clearance above `board.rules.effective_min_clearance()` (always `>= 0`).
    #[inline]
    pub fn excess_clearance(&self, id: Option<NetId>) -> Nm {
        Nm((self.clearance(id).0 - self.base_clearance.0).max(0))
    }

    /// Effective minimum clearance for a filled zone on `net` with optional per-zone override.
    #[inline]
    pub fn zone_clearance(&self, net: NetId, zone_clearance: Option<Nm>) -> Nm {
        let base = self.clearance(Some(net));
        zone_clearance.map_or(base, |zc| base.max(zc))
    }

    /// Excess clearance above `board.rules.effective_min_clearance()` for a filled zone.
    #[inline]
    pub fn zone_excess_clearance(&self, net: NetId, zone_clearance: Option<Nm>) -> Nm {
        Nm((self.zone_clearance(net, zone_clearance).0 - self.base_clearance.0).max(0))
    }

    /// Approximate heap allocation footprint in bytes.
    #[inline]
    pub fn heap_bytes(&self) -> usize {
        let vec_bytes = (self.trace_widths.capacity()
            + self.target_trace_widths.capacity()
            + self.clearances.capacity())
            * size_of::<Nm>();
        let map_bytes = match &self.slots {
            NetSlotMap::DenseOneBased(_) => 0,
            NetSlotMap::Sparse(map) => {
                map.capacity() * (size_of::<NetId>() + size_of::<usize>() + 1)
            }
        };
        vec_bytes + map_bytes
    }
}

/// Measured clearance shortfall and witness location from a pairwise rule check.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct ClearanceHit {
    /// Measured edge-to-edge clearance in nanometers.
    pub actual_nm: f64,
    /// Required minimum clearance in nanometers (before applying `tolerance_nm`).
    pub required_nm: f64,
    /// Representative witness point (typically the midpoint of the closest pair).
    pub location: Point,
}

/// Combined copper-to-copper and hole-to-copper evaluation outcome for a feature pair.
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct PairClearanceOutcome {
    /// Copper-to-copper clearance violation, if any.
    pub copper: Option<ClearanceHit>,
    /// Hole-to-copper clearance violation, if any.
    pub hole: Option<ClearanceHit>,
}

impl PairClearanceOutcome {
    /// Returns `true` if either copper clearance or hole-to-copper clearance was violated.
    #[inline]
    pub fn has_violation(&self) -> bool {
        self.copper.is_some() || self.hole.is_some()
    }
}

/// Mechanical drill-to-drill violation between two drilled barrels with overlapping vertical spans.
#[derive(Copy, Clone, Debug, PartialEq)]
pub enum DrillPairViolation {
    /// Barrels overlap (`barrel_sep < 0 + tolerance_nm`).
    DrillOverlap {
        /// Measured centerline distance (or effective equivalent for oval slots) in nanometers.
        actual_center_dist_nm: f64,
        /// Required minimum centerline separation in nanometers.
        required_center_dist_nm: f64,
        /// Representative witness point.
        location: Point,
    },
    /// Barrels do not overlap, but edge-to-edge separation is below `min_hole_to_hole`.
    HoleToHole {
        /// Measured non-negative barrel separation in nanometers.
        actual_sep_nm: f64,
        /// Required minimum hole-to-hole separation in nanometers.
        required_sep_nm: f64,
        /// Representative witness point.
        location: Point,
    },
}

/// Same-net SMD via-in-pad evaluation result (`VP-001`).
#[derive(Copy, Clone, Debug, PartialEq)]
pub enum ViaInPadViolation {
    /// Hard violation: via placement inside this pad is disallowed by [`ViaInPadPolicy`].
    PolicyDisallowed {
        /// Shared copper layer where the overlap occurs.
        layer: LayerId,
        /// Representative witness point.
        location: Point,
    },
    /// Advisory warning: permitted under [`ViaInPadPolicy::AllowAll`] but risks solder wicking.
    SolderWickingRisk {
        /// Shared copper layer where the overlap occurs.
        layer: LayerId,
        /// Representative witness point.
        location: Point,
    },
}

/// Combined pairwise evaluation outcome for two vias.
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct ViaViaOutcome {
    /// Mechanical drill-to-drill violation (`DrillOverlap` or `HoleToHole`), if any.
    pub drill: Option<DrillPairViolation>,
    /// Shared copper layer for any clearance / hole-clearance violation.
    pub layer: Option<LayerId>,
    /// Copper and/or hole-to-copper clearance violations on `layer`.
    pub clearance: PairClearanceOutcome,
}

impl ViaViaOutcome {
    /// Returns `true` if any drill, copper clearance, or hole-to-copper violation occurred.
    #[inline]
    pub fn has_violation(&self) -> bool {
        self.drill.is_some() || self.clearance.has_violation()
    }
}

/// Combined pairwise evaluation outcome for a via and a pad.
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct ViaPadOutcome {
    /// Mechanical drill-to-drill violation (`DrillOverlap` or `HoleToHole`), if any.
    pub drill: Option<DrillPairViolation>,
    /// Same-net SMD via-in-pad policy error or solder-wicking warning, if any.
    pub via_in_pad: Option<ViaInPadViolation>,
    /// Primary shared layer for copper/hole clearance checks.
    pub primary_layer: Option<LayerId>,
    /// Primary copper and/or hole-to-copper clearance violations on `primary_layer`.
    pub primary: PairClearanceOutcome,
    /// Secondary layer when an unflashed via barrel vs flashed pad AND a flashed via vs pad
    /// drill barrel occur on distinct layers.
    pub secondary_layer: Option<LayerId>,
    /// Secondary barrel-only clearance violation on `secondary_layer`.
    pub secondary: PairClearanceOutcome,
}

impl ViaPadOutcome {
    /// Returns `true` if any hard violation occurred (excluding advisory [`ViaInPadViolation::SolderWickingRisk`]).
    #[inline]
    pub fn has_hard_violation(&self) -> bool {
        self.drill.is_some()
            || matches!(
                self.via_in_pad,
                Some(ViaInPadViolation::PolicyDisallowed { .. })
            )
            || self.primary.has_violation()
            || self.secondary.has_violation()
    }
}

/// Returns `true` when `pad` has a drill barrel and no flashed copper extending beyond
/// that barrel on `layer` (unflashed THT barrel, circular NPTH, or oval NPTH slot).
#[inline]
pub fn is_barrel_only_on_layer(pad: &Pad, layer: LayerId) -> bool {
    pad.drill.is_some() && (!pad.layers.contains(layer) || pad.copper_enclosed_by_drill())
}

/// Returns `true` when `via` has a flashed annular copper ring extending beyond its drill
/// barrel on `layer`.
#[inline]
pub fn via_has_flashed_ring(via: &Via, layer: LayerId) -> bool {
    via.is_flashed_on(layer) && via.diameter > via.drill
}

/// Select the layer in `valid_layers` spanned by `via` (and matching `pred`) with the
/// widest copper diameter on `via`, breaking ties in favor of the first (topmost) layer.
#[inline]
pub fn widest_via_layer(
    via: &Via,
    valid_layers: &[LayerId],
    mut pred: impl FnMut(LayerId) -> bool,
) -> Option<LayerId> {
    valid_layers
        .iter()
        .copied()
        .filter(|&l| via.spans_layer(l) && pred(l))
        .reduce(|best, l| {
            if via.copper_diameter_on(l) > via.copper_diameter_on(best) {
                l
            } else {
                best
            }
        })
}

/// Maximum copper radius (in nm) of `via` across `valid_layers`.
#[inline]
pub fn via_max_copper_radius_nm(via: &Via, valid_layers: &[LayerId]) -> f64 {
    if valid_layers.iter().any(|&l| via.is_flashed_on(l)) {
        via.diameter.half_f64()
    } else {
        via.drill.half_f64()
    }
}

/// Returns `true` when a via inside a regular (non-thermal) SMD pad triggers a `VP-001`
/// solder-wicking warning under [`ViaInPadPolicy::AllowAll`]:
/// not IPC-4761 VII filled-and-capped, and reaches an outer layer where either the pad opens
/// solder mask on that side (gated by outer copper layer presence) or the via is untented.
/// Inner-only buried vias reaching neither outer layer are exempt.
pub fn is_via_in_pad_solder_wicking_risk(
    board: &Board,
    pad: &Pad,
    via: &Via,
    top_layer: Option<LayerId>,
    bottom_layer: Option<LayerId>,
) -> bool {
    let prot = via.effective_protection(board.rules.via_protection);
    if prot.is_filled_and_capped() {
        return false;
    }
    let reaches_top = top_layer.is_some_and(|l| via.spans_layer(l));
    let reaches_bottom = bottom_layer.is_some_and(|l| via.spans_layer(l));
    let exposed_by_pad_mask =
        (reaches_top && top_layer.is_some_and(|l| pad.layers.contains(l)) && pad.mask_layers.front)
            || (reaches_bottom
                && bottom_layer.is_some_and(|l| pad.layers.contains(l))
                && pad.mask_layers.back);
    let untented_outer =
        (reaches_top && !prot.tented_front) || (reaches_bottom && !prot.tented_back);
    exposed_by_pad_mask || untented_outer
}

/// Edge-to-edge clearance and midpoint witness from a track segment (half-width `half_w`) to
/// `pad`'s drill barrel (`Circle` or rotated `Oval`).
#[inline]
pub fn segment_to_pad_drill_clearance(
    seg: Segment,
    half_w: f64,
    pad: &Pad,
) -> Option<(f64, Point)> {
    match pad.drill? {
        DrillShape::Circle(d) => {
            let cp = point_to_segment_closest_nm(pad.position, seg);
            Some((cp.distance_nm - half_w - d.half_f64(), cp.midpoint()))
        }
        DrillShape::Oval { .. } => {
            let cp = segment_to_pad_drill_closest_nm(seg, pad)?;
            Some((cp.distance_nm - half_w, cp.midpoint()))
        }
    }
}

/// Edge-to-edge clearance and midpoint witness from circular copper (radius `copper_r`) at
/// `pos` to `pad`'s drill barrel (`Circle` or rotated `Oval`).
#[inline]
pub fn point_to_pad_drill_clearance(pos: Point, copper_r: f64, pad: &Pad) -> Option<(f64, Point)> {
    match pad.drill? {
        DrillShape::Circle(d) => Some((
            pos.distance_nm(pad.position) - copper_r - d.half_f64(),
            Point::nm(
                pos.x.0.midpoint(pad.position.x.0),
                pos.y.0.midpoint(pad.position.y.0),
            ),
        )),
        DrillShape::Oval { .. } => {
            let dcp = point_to_pad_drill_closest_nm(pos, pad)?;
            Some((dcp.distance_nm - copper_r, dcp.midpoint()))
        }
    }
}

/// Required board-edge clearance in nanometers, incorporating `margin.extra_clearance_nm` via
/// `max(edge_clearance, extra_clearance_nm)`.
#[inline]
pub fn board_edge_required_nm(board: &Board, margin: LegalityMargin) -> f64 {
    board
        .rules
        .edge_clearance
        .0
        .max(0)
        .max(margin.extra_clearance_nm.max(0)) as f64
}

/// Evaluate a precomputed copper-edge board margin (`margin_nm - copper_radius`) against the
/// board's edge clearance rule and `margin`.
#[inline]
pub fn check_board_edge_margin(
    copper_margin_nm: f64,
    board: &Board,
    margin: LegalityMargin,
) -> bool {
    let req = board_edge_required_nm(board, margin);
    violates_clearance(copper_margin_nm, req, margin.tolerance_nm)
}

/// Evaluate a barrel-only feature (NPTH, unflashed THT pad, or unflashed via barrel) once
/// against `copper_req.max(min_hole_clr)` to avoid double-reporting `Clearance` and `HoleClearance`.
#[inline]
pub fn evaluate_barrel_only(
    actual_nm: f64,
    copper_req: f64,
    min_hole_clr: f64,
    location: Point,
    margin: LegalityMargin,
) -> PairClearanceOutcome {
    let combined_req = copper_req.max(min_hole_clr);
    if !violates_clearance(actual_nm, combined_req, margin.tolerance_nm) {
        return PairClearanceOutcome::default();
    }
    let hit = ClearanceHit {
        actual_nm,
        required_nm: combined_req,
        location,
    };
    if min_hole_clr > 0.0 && min_hole_clr >= copper_req {
        PairClearanceOutcome {
            copper: None,
            hole: Some(hit),
        }
    } else {
        PairClearanceOutcome {
            copper: Some(hit),
            hole: None,
        }
    }
}

/// Check whether a track segment on `layer` with half-width `half_w` violates `ko`.
///
/// Returns the closest midpoint witness on violation, or `None` if legal.
#[inline]
pub fn check_track_keepout(
    seg: Segment,
    layer: LayerId,
    half_w: f64,
    ko: &Keepout,
    margin: LegalityMargin,
) -> Option<Point> {
    if !ko.restrictions.tracks || !ko.layers.contains(layer) {
        return None;
    }
    let cp = segment_to_keepout_closest_nm(seg, ko);
    if violates_clearance(
        cp.distance_nm,
        half_w + margin.extra_f64(),
        margin.tolerance_nm,
    ) {
        Some(cp.midpoint())
    } else {
        None
    }
}

/// Check whether `via` violates `ko` on any shared layer in `valid_layers`.
///
/// Selects the widest spanned layer shared with `ko.layers` and returns `(shared_layer, witness)`
/// on violation, or `None` if legal.
#[inline]
pub fn check_via_keepout(
    via: &Via,
    valid_layers: &[LayerId],
    ko: &Keepout,
    margin: LegalityMargin,
) -> Option<(LayerId, Point)> {
    if !ko.restrictions.vias {
        return None;
    }
    let shared_layer = widest_via_layer(via, valid_layers, |l| ko.layers.contains(l))?;
    let cp = point_to_keepout_closest_nm(via.position, ko);
    let via_r = via
        .copper_diameter_on(shared_layer)
        .max(via.drill)
        .half_f64();
    if violates_clearance(
        cp.distance_nm,
        via_r + margin.extra_f64(),
        margin.tolerance_nm,
    ) {
        Some((shared_layer, cp.midpoint()))
    } else {
        None
    }
}

/// Check copper-to-copper clearance between two tracks (different nets, same layer).
#[inline]
pub fn check_track_track(
    seg_a: Segment,
    layer_a: LayerId,
    net_a: NetId,
    half_w_a: f64,
    track_b: &Track,
    net_index: &NetClearanceIndex,
    margin: LegalityMargin,
) -> Option<ClearanceHit> {
    if track_b.layer != layer_a || track_b.net == net_a {
        return None;
    }
    let req = net_index
        .effective_clearance(Some(net_a), Some(track_b.net))
        .0 as f64
        + margin.extra_f64();
    let cp = segment_to_segment_closest_nm(seg_a, track_b.segment());
    let actual = cp.distance_nm - half_w_a - track_b.width.half_f64();
    if violates_clearance(actual, req, margin.tolerance_nm) {
        Some(ClearanceHit {
            actual_nm: actual,
            required_nm: req,
            location: cp.midpoint(),
        })
    } else {
        None
    }
}

/// Check copper-to-copper and hole-to-copper clearances between a track segment and a pad.
pub fn check_track_pad(
    seg: Segment,
    layer: LayerId,
    net: NetId,
    half_w: f64,
    pad: &Pad,
    board: &Board,
    margin: LegalityMargin,
) -> PairClearanceOutcome {
    if pad.net == Some(net) {
        return PairClearanceOutcome::default();
    }
    let extra = margin.extra_f64();
    let copper_req = board.effective_pad_clearance(pad, Some(net)).0 as f64 + extra;
    let min_hole_clr = board.rules.effective_min_hole_clearance().0.max(0) as f64;
    let hole_req = if min_hole_clr > 0.0 {
        min_hole_clr + extra
    } else {
        0.0
    };

    if is_barrel_only_on_layer(pad, layer) {
        return match segment_to_pad_drill_clearance(seg, half_w, pad) {
            Some((actual, loc)) => evaluate_barrel_only(actual, copper_req, hole_req, loc, margin),
            None => PairClearanceOutcome::default(),
        };
    }
    if !pad.layers.contains(layer) {
        return PairClearanceOutcome::default();
    }

    let mut outcome = PairClearanceOutcome::default();
    let cp = segment_to_pad_closest_nm(seg, pad);
    let actual_cu = cp.distance_nm - half_w;
    if violates_clearance(actual_cu, copper_req, margin.tolerance_nm) {
        outcome.copper = Some(ClearanceHit {
            actual_nm: actual_cu,
            required_nm: copper_req,
            location: cp.midpoint(),
        });
    }
    if hole_req > 0.0
        && let Some((actual_hole, loc)) = segment_to_pad_drill_clearance(seg, half_w, pad)
        && violates_clearance(actual_hole, hole_req, margin.tolerance_nm)
    {
        outcome.hole = Some(ClearanceHit {
            actual_nm: actual_hole,
            required_nm: hole_req,
            location: loc,
        });
    }
    outcome
}

/// Check copper-to-copper and hole-to-copper clearances between a track segment and a via.
#[expect(clippy::too_many_arguments)]
pub fn check_track_via(
    seg: Segment,
    layer: LayerId,
    net: NetId,
    half_w: f64,
    via: &Via,
    board: &Board,
    net_index: &NetClearanceIndex,
    margin: LegalityMargin,
) -> PairClearanceOutcome {
    if !via.spans_layer(layer) || via.net == net {
        return PairClearanceOutcome::default();
    }
    let extra = margin.extra_f64();
    let copper_req = net_index.effective_clearance(Some(net), Some(via.net)).0 as f64 + extra;
    let min_hole_clr = board.rules.effective_min_hole_clearance().0.max(0) as f64;
    let hole_req = if min_hole_clr > 0.0 {
        min_hole_clr + extra
    } else {
        0.0
    };

    let cp = point_to_segment_closest_nm(via.position, seg);
    if !via_has_flashed_ring(via, layer) {
        let actual = cp.distance_nm - half_w - via.drill.half_f64();
        return evaluate_barrel_only(actual, copper_req, hole_req, cp.midpoint(), margin);
    }

    let mut outcome = PairClearanceOutcome::default();
    let actual_cu = cp.distance_nm - half_w - via.diameter.half_f64();
    if violates_clearance(actual_cu, copper_req, margin.tolerance_nm) {
        outcome.copper = Some(ClearanceHit {
            actual_nm: actual_cu,
            required_nm: copper_req,
            location: cp.midpoint(),
        });
    }
    if hole_req > 0.0 {
        let actual_hole = cp.distance_nm - half_w - via.drill.half_f64();
        if violates_clearance(actual_hole, hole_req, margin.tolerance_nm) {
            outcome.hole = Some(ClearanceHit {
                actual_nm: actual_hole,
                required_nm: hole_req,
                location: cp.midpoint(),
            });
        }
    }
    outcome
}

/// Partition an overlapping-span drilled barrel separation into `DrillOverlap`
/// (`barrel_sep < 0 + tolerance_nm`) vs. `HoleToHole` (`0 <= barrel_sep < min_hole_to_hole + tolerance_nm`).
#[inline]
fn evaluate_drill_separation(
    actual_center_dist: f64,
    min_drill_sep: f64,
    barrel_sep: f64,
    location: Point,
    min_hole_to_hole: Nm,
    margin: LegalityMargin,
) -> Option<DrillPairViolation> {
    if violates_clearance(barrel_sep, 0.0, margin.tolerance_nm) {
        Some(DrillPairViolation::DrillOverlap {
            actual_center_dist_nm: actual_center_dist,
            required_center_dist_nm: min_drill_sep,
            location,
        })
    } else {
        let req_f64 = min_hole_to_hole.0.max(0) as f64;
        if violates_clearance(barrel_sep, req_f64, margin.tolerance_nm) {
            Some(DrillPairViolation::HoleToHole {
                actual_sep_nm: barrel_sep.max(0.0),
                required_sep_nm: req_f64,
                location,
            })
        } else {
            None
        }
    }
}

/// Evaluate two circular drilled barrels (`pos_a`/`drill_a` and `pos_b`/`drill_b`) for
/// `DrillOverlap` or `HoleToHole`.
#[inline]
pub fn check_drill_pair(
    pos_a: Point,
    drill_a: Nm,
    pos_b: Point,
    drill_b: Nm,
    min_hole_to_hole: Nm,
    margin: LegalityMargin,
) -> Option<DrillPairViolation> {
    let center_dist = pos_a.distance_nm(pos_b);
    let min_drill_sep = drill_a.half_f64() + drill_b.half_f64();
    let loc = Point::nm(pos_a.x.0.midpoint(pos_b.x.0), pos_a.y.0.midpoint(pos_b.y.0));
    evaluate_drill_separation(
        center_dist,
        min_drill_sep,
        center_dist - min_drill_sep,
        loc,
        min_hole_to_hole,
        margin,
    )
}

/// Evaluate a circular via drill barrel against a drilled pad (`Circle` or rotated `Oval`) for
/// `DrillOverlap` or `HoleToHole`.
#[inline]
pub fn check_via_pad_drill_pair(
    via_pos: Point,
    via_drill: Nm,
    pad: &Pad,
    min_hole_to_hole: Nm,
    margin: LegalityMargin,
) -> Option<DrillPairViolation> {
    let pad_drill = pad.drill?;
    match pad_drill {
        DrillShape::Circle(d) => check_drill_pair(
            via_pos,
            via_drill,
            pad.position,
            d,
            min_hole_to_hole,
            margin,
        ),
        DrillShape::Oval { width, height } => {
            let (sep, loc) = via_drill_to_pad_drill_separation_nm(via_pos, via_drill, pad)?;
            let min_drill_sep = via_drill.half_f64() + width.min(height).half_f64();
            evaluate_drill_separation(
                (sep + min_drill_sep).max(0.0),
                min_drill_sep,
                sep,
                loc,
                min_hole_to_hole,
                margin,
            )
        }
    }
}

/// Evaluate all pairwise rules between two vias: **Via Span** overlap, **Drill Overlap**,
/// **Hole-to-Hole**, per-layer annular flashing, copper-to-copper clearance, and
/// **Hole-to-Copper Clearance**.
pub fn check_via_via(
    via_a: &Via,
    via_b: &Via,
    valid_layers: &[LayerId],
    board: &Board,
    net_index: &NetClearanceIndex,
    margin: LegalityMargin,
) -> ViaViaOutcome {
    let mut outcome = ViaViaOutcome::default();
    let min_hole_to_hole = board.rules.effective_min_hole_to_hole();

    // 1. Drill-to-drill check for overlapping-span vias (same-net and foreign-net).
    if via_a.spans_overlap(via_b) {
        outcome.drill = check_drill_pair(
            via_a.position,
            via_a.drill,
            via_b.position,
            via_b.drill,
            min_hole_to_hole,
            margin,
        );
    }

    if via_a.net == via_b.net {
        return outcome;
    }

    // 2. Find worst-case shared spanned layer and per-via flashing presence.
    let mut best_shared: Option<(LayerId, f64, f64)> = None;
    let mut a_flashed_any = false;
    let mut b_flashed_any = false;
    for &l in valid_layers {
        if via_a.spans_layer(l) && via_b.spans_layer(l) {
            let af = via_has_flashed_ring(via_a, l);
            let bf = via_has_flashed_ring(via_b, l);
            a_flashed_any |= af;
            b_flashed_any |= bf;
            let ra = if af {
                via_a.diameter.half_f64()
            } else {
                via_a.drill.half_f64()
            };
            let rb = if bf {
                via_b.diameter.half_f64()
            } else {
                via_b.drill.half_f64()
            };
            if best_shared.is_none_or(|(_, ba, bb)| (ra + rb) > (ba + bb)) {
                best_shared = Some((l, ra, rb));
            }
        }
    }

    let Some((shared_layer, best_ra, best_rb)) = best_shared else {
        return outcome;
    };

    let extra = margin.extra_f64();
    let copper_req = net_index
        .effective_clearance(Some(via_a.net), Some(via_b.net))
        .0 as f64
        + extra;
    let min_hole_clr = board.rules.effective_min_hole_clearance().0.max(0) as f64;
    let hole_req = if min_hole_clr > 0.0 {
        min_hole_clr + extra
    } else {
        0.0
    };
    let center_dist = via_a.position.distance_nm(via_b.position);
    let loc = Point::nm(
        via_a.position.x.0.midpoint(via_b.position.x.0),
        via_a.position.y.0.midpoint(via_b.position.y.0),
    );
    outcome.layer = Some(shared_layer);

    if !a_flashed_any || !b_flashed_any {
        let actual = center_dist - best_ra - best_rb;
        outcome.clearance = evaluate_barrel_only(actual, copper_req, hole_req, loc, margin);
    } else {
        let actual = center_dist - best_ra - best_rb;
        if violates_clearance(actual, copper_req, margin.tolerance_nm) {
            outcome.clearance.copper = Some(ClearanceHit {
                actual_nm: actual,
                required_nm: copper_req,
                location: loc,
            });
        }
        if hole_req > 0.0 {
            let sep_ab = center_dist - via_a.drill.half_f64() - via_b.diameter.half_f64();
            let sep_ba = center_dist - via_b.drill.half_f64() - via_a.diameter.half_f64();
            let best_hole = sep_ab.min(sep_ba);
            if violates_clearance(best_hole, hole_req, margin.tolerance_nm) {
                outcome.clearance.hole = Some(ClearanceHit {
                    actual_nm: best_hole,
                    required_nm: hole_req,
                    location: loc,
                });
            }
        }
    }

    outcome
}

/// Evaluate all pairwise rules between a via and a pad: **Drill Overlap**, **Hole-to-Hole**,
/// same-net SMD via-in-pad policy + solder-wicking risk, per-layer annular flashing,
/// copper-to-copper clearance, and **Hole-to-Copper Clearance**.
#[expect(clippy::too_many_arguments)]
pub fn check_via_pad(
    via: &Via,
    pad: &Pad,
    is_exposed_thermal_pad: bool,
    valid_layers: &[LayerId],
    board: &Board,
    top_layer: Option<LayerId>,
    bottom_layer: Option<LayerId>,
    margin: LegalityMargin,
) -> ViaPadOutcome {
    let mut outcome = ViaPadOutcome::default();
    let min_hole_to_hole = board.rules.effective_min_hole_to_hole();

    // 1. Drill-to-drill check for ALL drilled pads (same-net and foreign-net, THT and NPTH).
    if pad.drill.is_some() {
        outcome.drill =
            check_via_pad_drill_pair(via.position, via.drill, pad, min_hole_to_hole, margin);
    }

    // 2. Same-net SMD via-in-pad check.
    if pad.net == Some(via.net) {
        if pad.is_smd()
            && let Some(shared_layer) =
                widest_via_layer(via, valid_layers, |l| pad.layers.contains(l))
        {
            let cp = point_to_pad_closest_nm(via.position, pad);
            let via_r = via
                .copper_diameter_on(shared_layer)
                .max(via.drill)
                .half_f64();
            if violates_clearance(cp.distance_nm, via_r, margin.tolerance_nm) {
                if !board.allows_via_in_pad(pad, is_exposed_thermal_pad, Some(via)) {
                    outcome.via_in_pad = Some(ViaInPadViolation::PolicyDisallowed {
                        layer: shared_layer,
                        location: cp.midpoint(),
                    });
                } else if board.rules.via_in_pad == ViaInPadPolicy::AllowAll
                    && !is_exposed_thermal_pad
                    && is_via_in_pad_solder_wicking_risk(board, pad, via, top_layer, bottom_layer)
                {
                    outcome.via_in_pad = Some(ViaInPadViolation::SolderWickingRisk {
                        layer: shared_layer,
                        location: cp.midpoint(),
                    });
                }
            }
        }
        return outcome;
    }

    // 3. Foreign / unconnected / NPTH pad clearances.
    let extra = margin.extra_f64();
    let copper_req = board.effective_pad_clearance(pad, Some(via.net)).0 as f64 + extra;
    let min_hole_clr = board.rules.effective_min_hole_clearance().0.max(0) as f64;
    let hole_req = if min_hole_clr > 0.0 {
        min_hole_clr + extra
    } else {
        0.0
    };
    let via_r = via.diameter.half_f64();

    let both_flashed_layer = valid_layers.iter().copied().find(|&l| {
        via_has_flashed_ring(via, l) && pad.layers.contains(l) && !is_barrel_only_on_layer(pad, l)
    });

    if let Some(shared_layer) = both_flashed_layer {
        outcome.primary_layer = Some(shared_layer);
        let cp = point_to_pad_closest_nm(via.position, pad);
        let actual_cu = cp.distance_nm - via_r;
        if violates_clearance(actual_cu, copper_req, margin.tolerance_nm) {
            outcome.primary.copper = Some(ClearanceHit {
                actual_nm: actual_cu,
                required_nm: copper_req,
                location: cp.midpoint(),
            });
        }
        if hole_req > 0.0 {
            let mut best_hole = cp.distance_nm - via.drill.half_f64();
            let mut best_loc = cp.midpoint();
            if let Some((sep_pad_drill, drill_loc)) =
                point_to_pad_drill_clearance(via.position, via_r, pad)
                && sep_pad_drill < best_hole
            {
                best_hole = sep_pad_drill;
                best_loc = drill_loc;
            }
            if violates_clearance(best_hole, hole_req, margin.tolerance_nm) {
                outcome.primary.hole = Some(ClearanceHit {
                    actual_nm: best_hole,
                    required_nm: hole_req,
                    location: best_loc,
                });
            }
        }
    } else {
        let pad_flashed_via_barrel_layer = valid_layers.iter().copied().find(|&l| {
            via.spans_layer(l) && pad.layers.contains(l) && !is_barrel_only_on_layer(pad, l)
        });
        let mut checked_pad_flashed = false;
        if let Some(shared_layer) = pad_flashed_via_barrel_layer {
            checked_pad_flashed = true;
            outcome.primary_layer = Some(shared_layer);
            let cp = point_to_pad_closest_nm(via.position, pad);
            let actual = cp.distance_nm - via.drill.half_f64();
            outcome.primary =
                evaluate_barrel_only(actual, copper_req, hole_req, cp.midpoint(), margin);
        }
        if let Some(report_layer) = widest_via_layer(via, valid_layers, |l| {
            !checked_pad_flashed || via_has_flashed_ring(via, l)
        }) && let Some((actual, loc)) = point_to_pad_drill_clearance(
            via.position,
            via.copper_diameter_on(report_layer).half_f64(),
            pad,
        ) {
            let res = evaluate_barrel_only(actual, copper_req, hole_req, loc, margin);
            if !checked_pad_flashed {
                outcome.primary_layer = Some(report_layer);
                outcome.primary = res;
            } else {
                outcome.secondary_layer = Some(report_layer);
                outcome.secondary = res;
            }
        }
    }

    outcome
}

/// Evaluate a precomputed edge-to-edge clearance between a track and a netless [`CopperGraphic`].
#[inline]
pub fn check_track_copper_graphic_clearance(
    net: NetId,
    actual_nm: f64,
    location: Point,
    net_index: &NetClearanceIndex,
    margin: LegalityMargin,
) -> Option<ClearanceHit> {
    let req = net_index.effective_clearance(Some(net), None).0 as f64 + margin.extra_f64();
    if violates_clearance(actual_nm, req, margin.tolerance_nm) {
        Some(ClearanceHit {
            actual_nm,
            required_nm: req,
            location,
        })
    } else {
        None
    }
}

/// Check whether a track segment on `layer` with half-width `half_w` violates a [`CopperGraphic`].
#[inline]
pub fn check_track_copper_graphic(
    seg: Segment,
    layer: LayerId,
    net: NetId,
    half_w: f64,
    cg: &CopperGraphic,
    net_index: &NetClearanceIndex,
    margin: LegalityMargin,
) -> bool {
    if cg.layer != layer {
        return false;
    }
    let req = net_index.effective_clearance(Some(net), None).0 as f64 + margin.extra_f64();
    let actual = segment_to_copper_graphic_distance_nm(seg, cg) - half_w;
    violates_clearance(actual, req, margin.tolerance_nm)
}

/// Evaluate precomputed center-to-graphic-edge distance between `via` and a netless
/// [`CopperGraphic`] on a spanned layer.
#[inline]
pub fn check_via_copper_graphic_distance(
    via: &Via,
    center_to_graphic_edge_nm: f64,
    location: Point,
    board: &Board,
    net_index: &NetClearanceIndex,
    margin: LegalityMargin,
) -> PairClearanceOutcome {
    let extra = margin.extra_f64();
    let copper_req = net_index.effective_clearance(Some(via.net), None).0 as f64 + extra;
    let min_hole_clr = board.rules.effective_min_hole_clearance().0.max(0) as f64;
    let hole_req = if min_hole_clr > 0.0 {
        min_hole_clr + extra
    } else {
        0.0
    };
    let actual_cu = center_to_graphic_edge_nm - via.diameter.half_f64();
    let mut outcome = PairClearanceOutcome::default();
    if violates_clearance(actual_cu, copper_req, margin.tolerance_nm) {
        outcome.copper = Some(ClearanceHit {
            actual_nm: actual_cu,
            required_nm: copper_req,
            location,
        });
    }
    if hole_req > 0.0 {
        let actual_hole = center_to_graphic_edge_nm - via.drill.half_f64();
        if violates_clearance(actual_hole, hole_req, margin.tolerance_nm) {
            outcome.hole = Some(ClearanceHit {
                actual_nm: actual_hole,
                required_nm: hole_req,
                location,
            });
        }
    }
    outcome
}

/// Check whether `via` violates a [`CopperGraphic`] (respecting `via.spans_layer(cg.layer)`).
#[inline]
pub fn check_via_copper_graphic(
    via: &Via,
    cg: &CopperGraphic,
    board: &Board,
    net_index: &NetClearanceIndex,
    margin: LegalityMargin,
) -> bool {
    if !via.spans_layer(cg.layer) {
        return false;
    }
    let dist = match &cg.shape {
        CopperGraphicShape::Segment { .. } | CopperGraphicShape::Polygon(_) => {
            point_to_copper_graphic_distance_nm(via.position, cg)
        }
    };
    check_via_copper_graphic_distance(via, dist, via.position, board, net_index, margin)
        .has_violation()
}

#[cfg(test)]
mod tests {
    use crate::board::{
        KeepoutRestrictions, Layer, LayerRole, LayerSet, Net, PadMaskSides, PadProperty, PadShape,
        ViaProtection,
    };
    use crate::geom::Rect;
    use crate::ids::PadId;
    use crate::solution::ViaKind;

    use super::*;

    fn make_via(
        net: NetId,
        pos: Point,
        diameter: Nm,
        drill: Nm,
        start_layer: LayerId,
        end_layer: LayerId,
    ) -> Via {
        Via {
            net,
            position: pos,
            diameter,
            drill,
            start_layer,
            end_layer,
            protection: None,
            kind: ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        }
    }

    fn make_pad(
        pos: Point,
        shape: PadShape,
        drill: Option<DrillShape>,
        layers: LayerSet,
        net: Option<NetId>,
    ) -> Pad {
        Pad {
            id: PadId(0),
            name: "P1".to_string(),
            identity: None,
            property: PadProperty::None,
            mask_layers: PadMaskSides::default(),
            position: pos,
            copper_offset: Point::ORIGIN,
            shape,
            rotation_mdeg: 0,
            drill,
            layers,
            net,
            zone_connect: None,
            clearance: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        }
    }

    #[test]
    fn net_clearance_index_dense_sparse_duplicates_and_zones() {
        let mut b = Board::builder("dense", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let n1 = b.add_net("SIG");
        let n2 = b.add_net("HV");
        let n3 = b.add_net("NECK");
        let mut board = b.build();
        board.nets[1].clearance = Some(Nm::from_um(500));
        board.nets[1].trace_width = Some(Nm::from_um(400));
        board.nets[2].clearance = Some(Nm::from_um(100)); // < global 200um
        board.nets[2].trace_width = Some(Nm::from_um(150));

        let idx = NetClearanceIndex::new(&board);
        assert!(matches!(idx.slots, NetSlotMap::DenseOneBased(3)));
        assert_eq!(idx.slot(n1), Some(0));
        assert_eq!(idx.slot(n2), Some(1));
        assert_eq!(idx.slot(n3), Some(2));
        assert_eq!(idx.slot(NetId(0)), None);
        assert_eq!(idx.slot(NetId(4)), None);
        assert!(idx.heap_bytes() > 0);

        assert_eq!(idx.trace_width(n1), board.rules.trace_width);
        assert_eq!(idx.trace_width(n2), Nm::from_um(400));
        assert_eq!(idx.trace_width(n3), Nm::from_um(150));
        assert_eq!(idx.trace_width(NetId(99)), board.rules.trace_width);
        assert_eq!(idx.target_trace_width(n2), Nm::from_um(400));
        assert_eq!(idx.target_trace_width(NetId(99)), board.rules.trace_width);

        assert_eq!(idx.clearance(None), board.rules.clearance);
        assert_eq!(idx.clearance(Some(n1)), board.rules.clearance);
        assert_eq!(idx.clearance(Some(n2)), Nm::from_um(500));
        assert_eq!(idx.clearance(Some(n3)), board.rules.clearance);
        assert_eq!(idx.clearance(Some(NetId(99))), board.rules.clearance);

        assert_eq!(idx.excess_clearance(None), Nm::ZERO);
        assert_eq!(idx.excess_clearance(Some(n1)), Nm::ZERO);
        assert_eq!(idx.excess_clearance(Some(n2)), Nm::from_um(300));
        assert_eq!(idx.excess_clearance(Some(n3)), Nm::ZERO);
        assert_eq!(
            idx.effective_clearance(Some(n1), Some(n2)),
            Nm::from_um(500)
        );
        assert_eq!(
            idx.zone_excess_clearance(n2, Some(Nm::from_um(700))),
            Nm::from_um(500)
        );
        assert_eq!(
            idx.zone_excess_clearance(n2, Some(Nm::from_um(300))),
            Nm::from_um(300)
        );
        assert_eq!(idx.zone_excess_clearance(n2, None), Nm::from_um(300));

        // Sparse + duplicate first-wins fallback.
        let mut sparse_board =
            Board::builder("sparse", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).build();
        let mut dup_first = Net::new(NetId(10), "FIRST");
        dup_first.clearance = Some(Nm::from_um(600));
        let mut dup_second = Net::new(NetId(10), "SECOND");
        dup_second.clearance = Some(Nm::from_um(900));
        sparse_board.nets = vec![Net::new(NetId(0), "ZERO"), dup_first, dup_second];

        let s_idx = NetClearanceIndex::new(&sparse_board);
        assert!(matches!(s_idx.slots, NetSlotMap::Sparse(_)));
        assert_eq!(s_idx.slot(NetId(0)), Some(0));
        assert_eq!(s_idx.slot(NetId(10)), Some(1));
        assert_eq!(s_idx.clearance(Some(NetId(10))), Nm::from_um(600));
        assert_eq!(s_idx.slot(NetId(1)), None);
        assert!(s_idx.heap_bytes() > 0);
    }

    #[test]
    fn tolerance_margin_and_board_edge_checks() {
        // Permissive DRC (-1 nm).
        assert!(!violates_clearance(100.0, 101.0, DRC_TOLERANCE_NM));
        assert!(!violates_clearance(100.5, 101.0, DRC_TOLERANCE_NM));
        assert!(violates_clearance(99.5, 101.0, DRC_TOLERANCE_NM));

        // Conservative pour (+16 nm).
        assert!(!violates_clearance(116.0, 100.0, POUR_TOLERANCE_NM));
        assert!(violates_clearance(115.9, 100.0, POUR_TOLERANCE_NM));

        let mut board = Board::builder("edge", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).build();
        board.rules.edge_clearance = Nm(400_000);
        assert_eq!(
            board_edge_required_nm(&board, LegalityMargin::DRC),
            400_000.0
        );
        assert_eq!(
            board_edge_required_nm(&board, LegalityMargin::pour(-50)),
            400_000.0
        );
        assert_eq!(
            board_edge_required_nm(&board, LegalityMargin::pour(600_000)),
            600_000.0
        );
        assert!(check_board_edge_margin(
            400_015.0,
            &board,
            LegalityMargin::pour(0)
        ));
        assert!(!check_board_edge_margin(
            400_016.0,
            &board,
            LegalityMargin::pour(0)
        ));
        assert!(!check_board_edge_margin(
            399_999.0,
            &board,
            LegalityMargin::DRC
        ));
        assert!(check_board_edge_margin(
            399_998.0,
            &board,
            LegalityMargin::DRC
        ));
    }

    #[test]
    fn keepout_via_span_and_layer_scoping() {
        let valid_layers = [LayerId(0), LayerId(1), LayerId(2)];
        let ko = Keepout {
            name: "top_only".to_string(),
            rect: Rect::from_mm(5.0, 5.0, 7.0, 7.0),
            polygon: None,
            layers: LayerSet::Single(LayerId(0)),
            restrictions: KeepoutRestrictions {
                tracks: true,
                vias: true,
                copper_pours: false,
            },
        };
        let blind_lower = make_via(
            NetId(1),
            Point::mm(6.0, 6.0),
            Nm(600_000),
            Nm(300_000),
            LayerId(1),
            LayerId(2),
        );
        // Blind via L1..=L2 does not span L0 keepout.
        assert!(check_via_keepout(&blind_lower, &valid_layers, &ko, LegalityMargin::DRC).is_none());
        assert!(
            check_via_keepout(&blind_lower, &valid_layers, &ko, LegalityMargin::pour(0)).is_none()
        );

        let through = make_via(
            NetId(1),
            Point::mm(6.0, 6.0),
            Nm(600_000),
            Nm(300_000),
            LayerId(0),
            LayerId(2),
        );
        let hit = check_via_keepout(&through, &valid_layers, &ko, LegalityMargin::DRC).unwrap();
        assert_eq!(hit.0, LayerId(0));

        // Track keepout respects ko.layers.
        let seg = Segment::new(Point::mm(4.5, 6.0), Point::mm(7.5, 6.0));
        assert!(
            check_track_keepout(seg, LayerId(0), 100_000.0, &ko, LegalityMargin::DRC).is_some()
        );
        assert!(
            check_track_keepout(seg, LayerId(1), 100_000.0, &ko, LegalityMargin::DRC).is_none()
        );
    }

    #[test]
    fn via_via_span_flashing_drill_overlap_and_hole_clearance() {
        let mut b = Board::builder("vv", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");
        let mut board = b.build();
        board.layers = vec![
            Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
            Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Signal),
            Layer::with_role(LayerId(2), "B.Cu", LayerRole::Signal),
        ];
        board.rules.clearance = Nm(200_000);
        board.rules.min_hole_clearance = Some(Nm(300_000));
        board.rules.min_hole_to_hole = Some(Nm(250_000));
        let net_index = NetClearanceIndex::new(&board);
        let valid_layers = [LayerId(0), LayerId(1), LayerId(2)];

        // Disjoint blind/buried spans have no drill or copper conflict even at identical position.
        let v_top = make_via(
            n1,
            Point::mm(5.0, 5.0),
            Nm(600_000),
            Nm(300_000),
            LayerId(0),
            LayerId(0),
        );
        let v_bot = make_via(
            n2,
            Point::mm(5.0, 5.0),
            Nm(600_000),
            Nm(300_000),
            LayerId(2),
            LayerId(2),
        );
        assert!(
            !check_via_via(
                &v_top,
                &v_bot,
                &valid_layers,
                &board,
                &net_index,
                LegalityMargin::DRC
            )
            .has_violation()
        );

        // Same-net drill overlap vs hole-to-hole.
        let va = make_via(
            n1,
            Point::mm(5.0, 5.0),
            Nm(600_000),
            Nm(300_000),
            LayerId(0),
            LayerId(2),
        );
        let vb_overlap = make_via(
            n1,
            Point::nm(5_200_000, 5_000_000),
            Nm(600_000),
            Nm(300_000),
            LayerId(0),
            LayerId(2),
        );
        let out_ov = check_via_via(
            &va,
            &vb_overlap,
            &valid_layers,
            &board,
            &net_index,
            LegalityMargin::DRC,
        );
        assert!(matches!(
            out_ov.drill,
            Some(DrillPairViolation::DrillOverlap { .. })
        ));

        let vb_h2h = make_via(
            n1,
            Point::nm(5_400_000, 5_000_000),
            Nm(600_000),
            Nm(300_000),
            LayerId(0),
            LayerId(2),
        );
        let out_h2h = check_via_via(
            &va,
            &vb_h2h,
            &valid_layers,
            &board,
            &net_index,
            LegalityMargin::DRC,
        );
        assert!(matches!(
            out_h2h.drill,
            Some(DrillPairViolation::HoleToHole { .. })
        ));

        // Foreign-net flashed vias: center dist 850_000 -> copper sep 250_000 (>= 200_000 ok),
        // hole-to-copper sep = 850_000 - 150_000 - 300_000 = 400_000 (>= 300_000 ok).
        let vc_ok = make_via(
            n2,
            Point::nm(5_850_000, 5_000_000),
            Nm(600_000),
            Nm(300_000),
            LayerId(0),
            LayerId(2),
        );
        assert!(
            !check_via_via(
                &va,
                &vc_ok,
                &valid_layers,
                &board,
                &net_index,
                LegalityMargin::DRC
            )
            .has_violation()
        );

        // Center dist 740_000 -> copper sep 140_000 (< 200_000), hole sep 290_000 (< 300_000).
        let vc_bad = make_via(
            n2,
            Point::nm(5_740_000, 5_000_000),
            Nm(600_000),
            Nm(300_000),
            LayerId(0),
            LayerId(2),
        );
        let out_bad = check_via_via(
            &va,
            &vc_bad,
            &valid_layers,
            &board,
            &net_index,
            LegalityMargin::DRC,
        );
        assert!(out_bad.clearance.copper.is_some());
        assert!(out_bad.clearance.hole.is_some());
    }

    #[test]
    fn via_pad_barrel_only_via_in_pad_and_solder_wicking() {
        let mut b = Board::builder("vp", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");
        let mut board = b.build();
        board.layers = vec![
            Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
            Layer::with_role(LayerId(1), "B.Cu", LayerRole::Signal),
        ];
        board.rules.clearance = Nm(200_000);
        board.rules.min_hole_clearance = Some(Nm(300_000));
        let valid_layers = [LayerId(0), LayerId(1)];

        // Same-net SMD pad under Disallow vs AllowAll (solder wicking warning).
        let smd = make_pad(
            Point::mm(10.0, 10.0),
            PadShape::Circle {
                diameter: Nm(1_000_000),
            },
            None,
            LayerSet::Single(LayerId(0)),
            Some(n1),
        );
        let via = make_via(
            n1,
            Point::mm(10.0, 10.0),
            Nm(600_000),
            Nm(300_000),
            LayerId(0),
            LayerId(1),
        );

        board.rules.via_in_pad = ViaInPadPolicy::Disallow;
        let out_dis = check_via_pad(
            &via,
            &smd,
            false,
            &valid_layers,
            &board,
            Some(LayerId(0)),
            Some(LayerId(1)),
            LegalityMargin::DRC,
        );
        assert!(matches!(
            out_dis.via_in_pad,
            Some(ViaInPadViolation::PolicyDisallowed { .. })
        ));
        assert!(out_dis.has_hard_violation());

        board.rules.via_in_pad = ViaInPadPolicy::AllowAll;
        let out_warn = check_via_pad(
            &via,
            &smd,
            false,
            &valid_layers,
            &board,
            Some(LayerId(0)),
            Some(LayerId(1)),
            LegalityMargin::DRC,
        );
        assert!(matches!(
            out_warn.via_in_pad,
            Some(ViaInPadViolation::SolderWickingRisk { .. })
        ));
        assert!(!out_warn.has_hard_violation());

        // Filled-and-capped via suppresses solder-wicking warning.
        let mut via_capped = via.clone();
        via_capped.protection = Some(ViaProtection {
            tented_front: true,
            tented_back: true,
            filled: true,
            capped: true,
        });
        let out_ok = check_via_pad(
            &via_capped,
            &smd,
            false,
            &valid_layers,
            &board,
            Some(LayerId(0)),
            Some(LayerId(1)),
            LegalityMargin::DRC,
        );
        assert!(out_ok.via_in_pad.is_none());

        // Barrel-only foreign NPTH pad routes single combined violation to HoleClearance when min_hole_clr >= copper_req.
        let npth = make_pad(
            Point::mm(10.0, 10.0),
            PadShape::Circle {
                diameter: Nm(200_000),
            },
            Some(DrillShape::Circle(Nm(1_000_000))),
            LayerSet::All,
            None,
        );
        assert!(is_barrel_only_on_layer(&npth, LayerId(0)));
        let foreign_via = make_via(
            n2,
            Point::nm(11_050_000, 10_000_000),
            Nm(600_000),
            Nm(300_000),
            LayerId(0),
            LayerId(1),
        );
        // center dist = 1_050_000, via_r = 300_000, drill_r = 500_000 -> sep = 250_000 < min_hole_clr (300_000)
        let out_npth = check_via_pad(
            &foreign_via,
            &npth,
            false,
            &valid_layers,
            &board,
            Some(LayerId(0)),
            Some(LayerId(1)),
            LegalityMargin::DRC,
        );
        assert!(out_npth.primary.copper.is_none());
        assert!(out_npth.primary.hole.is_some());
    }

    #[test]
    fn track_pad_via_and_copper_graphic_checks() {
        let mut b = Board::builder("tpv", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");
        let mut board = b.build();
        board.rules.clearance = Nm(200_000);
        board.rules.min_hole_clearance = Some(Nm(300_000));
        let net_index = NetClearanceIndex::new(&board);

        let seg = Segment::new(Point::mm(2.0, 5.0), Point::mm(8.0, 5.0));
        let tr_other = Track {
            net: n2,
            layer: LayerId(0),
            start: Point::mm(2.0, 5.3),
            end: Point::mm(8.0, 5.3),
            width: Nm(200_000),
        };
        assert!(
            check_track_track(
                seg,
                LayerId(0),
                n1,
                100_000.0,
                &tr_other,
                &net_index,
                LegalityMargin::DRC
            )
            .is_some()
        );
        assert!(
            check_track_track(
                seg,
                LayerId(1),
                n1,
                100_000.0,
                &tr_other,
                &net_index,
                LegalityMargin::DRC
            )
            .is_none()
        );

        let cg = CopperGraphic {
            layer: LayerId(0),
            shape: CopperGraphicShape::Segment {
                start: Point::mm(2.0, 5.25),
                end: Point::mm(8.0, 5.25),
                width: Nm(100_000),
            },
        };
        assert!(check_track_copper_graphic(
            seg,
            LayerId(0),
            n1,
            100_000.0,
            &cg,
            &net_index,
            LegalityMargin::DRC
        ));
        assert!(!check_track_copper_graphic(
            seg,
            LayerId(1),
            n1,
            100_000.0,
            &cg,
            &net_index,
            LegalityMargin::DRC
        ));

        let via_l1 = make_via(
            n1,
            Point::mm(5.0, 5.25),
            Nm(600_000),
            Nm(300_000),
            LayerId(1),
            LayerId(1),
        );
        assert!(!check_via_copper_graphic(
            &via_l1,
            &cg,
            &board,
            &net_index,
            LegalityMargin::DRC
        ));
        let via_l0 = make_via(
            n1,
            Point::mm(5.0, 5.25),
            Nm(600_000),
            Nm(300_000),
            LayerId(0),
            LayerId(1),
        );
        assert!(check_via_copper_graphic(
            &via_l0,
            &cg,
            &board,
            &net_index,
            LegalityMargin::DRC
        ));

        // LegalityMargin::new clamps negative extra clearance to 0.
        assert_eq!(LegalityMargin::new(5.0, -100).extra_clearance_nm, 0);
        assert_eq!(LegalityMargin::new(5.0, 250).extra_f64(), 250.0);

        // via_max_copper_radius_nm: flashed vs completely unflashed via.
        assert_eq!(
            via_max_copper_radius_nm(&via_l0, &[LayerId(0), LayerId(1)]),
            300_000.0
        );
        let mut unflashed_via = via_l0.clone();
        unflashed_via.flashed_layers = Some(LayerSet::Single(LayerId(99)));
        assert_eq!(
            via_max_copper_radius_nm(&unflashed_via, &[LayerId(0), LayerId(1)]),
            150_000.0
        );

        // evaluate_barrel_only routes equal min_hole_clr == copper_req > 0 to hole, else copper.
        let eq_out = evaluate_barrel_only(50.0, 200.0, 200.0, Point::ORIGIN, LegalityMargin::DRC);
        assert!(eq_out.copper.is_none() && eq_out.hole.is_some());
        let cu_out = evaluate_barrel_only(50.0, 250.0, 200.0, Point::ORIGIN, LegalityMargin::DRC);
        assert!(cu_out.copper.is_some() && cu_out.hole.is_none());
        let zero_hole_out =
            evaluate_barrel_only(50.0, 200.0, 0.0, Point::ORIGIN, LegalityMargin::DRC);
        assert!(zero_hole_out.copper.is_some() && zero_hole_out.hole.is_none());
        let pass_out =
            evaluate_barrel_only(250.0, 200.0, 200.0, Point::ORIGIN, LegalityMargin::DRC);
        assert!(!pass_out.has_violation());

        // check_track_pad: same-net, unspanned SMD, flashed THT (copper + hole), unflashed THT.
        let smd_l1 = make_pad(
            Point::mm(5.0, 5.2),
            PadShape::Circle {
                diameter: Nm(400_000),
            },
            None,
            LayerSet::Single(LayerId(1)),
            Some(n2),
        );
        assert!(
            !check_track_pad(
                seg,
                LayerId(0),
                n1,
                100_000.0,
                &smd_l1,
                &board,
                LegalityMargin::DRC
            )
            .has_violation()
        );
        let tht_pad = make_pad(
            Point::mm(5.0, 5.65),
            PadShape::Circle {
                diameter: Nm(800_000),
            },
            Some(DrillShape::Circle(Nm(600_000))),
            LayerSet::Single(LayerId(0)),
            Some(n2),
        );
        // Track at y=5.0 (half_w=0.1mm), pad at y=5.65 (r=0.4mm, drill_r=0.3mm):
        // copper sep = 0.15mm < 0.2mm, hole sep = 0.25mm < 0.3mm.
        let tp_flashed = check_track_pad(
            seg,
            LayerId(0),
            n1,
            100_000.0,
            &tht_pad,
            &board,
            LegalityMargin::DRC,
        );
        assert!(tp_flashed.copper.is_some() && tp_flashed.hole.is_some());
        // On L1, tht_pad is barrel-only -> single HoleClearance (min_hole_clr 0.3 >= copper 0.2).
        let tp_barrel = check_track_pad(
            seg,
            LayerId(1),
            n1,
            100_000.0,
            &tht_pad,
            &board,
            LegalityMargin::DRC,
        );
        assert!(tp_barrel.copper.is_none() && tp_barrel.hole.is_some());

        // check_track_via: flashed vs unflashed via.
        let tv_flashed = check_track_via(
            seg,
            LayerId(0),
            n2,
            100_000.0,
            &via_l0,
            &board,
            &net_index,
            LegalityMargin::DRC,
        );
        assert!(tv_flashed.copper.is_some() && tv_flashed.hole.is_some());
        let tv_barrel = check_track_via(
            seg,
            LayerId(0),
            n2,
            100_000.0,
            &unflashed_via,
            &board,
            &net_index,
            LegalityMargin::DRC,
        );
        assert!(tv_barrel.copper.is_none() && tv_barrel.hole.is_some());

        // check_track_copper_graphic_clearance with extra clearance.
        assert!(
            check_track_copper_graphic_clearance(
                n1,
                250_000.0,
                Point::ORIGIN,
                &net_index,
                LegalityMargin::pour(100_000)
            )
            .is_some()
        );
        assert!(
            check_track_copper_graphic_clearance(
                n1,
                300_016.0,
                Point::ORIGIN,
                &net_index,
                LegalityMargin::pour(100_000)
            )
            .is_none()
        );
    }
}
