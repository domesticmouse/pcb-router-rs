use std::cmp::Ordering;
use std::collections::BinaryHeap;
use std::ops::ControlFlow;

use pcb_core::distance::{
    point_to_indexed_board_margin_closest_nm, point_to_keepout_distance_nm,
    point_to_outline_margin_nm, point_to_segment_distance_nm, segment_to_keepout_distance_nm,
    segment_to_outline_margin_nm, segment_to_segment_distance_nm,
};
use pcb_core::spatial::{AabbEntry, AabbTree, IndexedPolygon};
use pcb_core::{
    Board, IndexedPlaneTrunk, LayerRole, NetId, Nm, Point, Rect, RouteError, RouteSeed, Segment,
    Track, Via, resolve_layer_index,
};

use crate::GridConfig;
use crate::astar::HeapItem;
use crate::obstacles::PadObstacleGrid;
use crate::pour_penalties::{AntipadWebGrid, PourPenaltyGrid};
use crate::seed::FixedCopperObstacles;

/// Soft orthogonal step penalty applied on `LayerRole::Power` layers when
/// `RouteSeed::allow_power_layer_tracks` is `true` (ADR-0009).
const POWER_LAYER_TRACK_COST_ORTHO: u32 = 250;

/// Bit flags packed into [`GridEngine::static_flags`].
pub(crate) const STATIC_TRACK_BLOCKED: u8 = 0x01;
pub(crate) const STATIC_VIA_BLOCKED: u8 = 0x02;
pub(crate) const STATIC_DIAG_SLASH_BLOCKED: u8 = 0x04;
pub(crate) const STATIC_DIAG_BSLASH_BLOCKED: u8 = 0x08;
pub(crate) const STATIC_ORTHO_E_BLOCKED: u8 = 0x10;
pub(crate) const STATIC_ORTHO_N_BLOCKED: u8 = 0x20;
pub(crate) const PAD_EDGE_NEARBY: u8 = 0x40;
pub(crate) const FIXED_EDGE_NEARBY: u8 = 0x80;

/// Returns `true` when `(active_w, active_clr)` can require strictly more track clearance than
/// the default-anchored radius `base_w/2 + max(c_foreign, base_clr)` against at least one foreign
/// feature clearance `c_foreign`.
#[inline]
pub(crate) fn can_expand_track_clearance(
    active_w: Nm,
    active_clr: Nm,
    base_w: Nm,
    base_clr: Nm,
) -> bool {
    active_w.half_f64() + (active_clr.max(base_clr).0 as f64)
        > base_w.half_f64() + (base_clr.0 as f64)
}

/// Returns `true` when `(active_w, active_clr)` can require strictly more track or via clearance
/// than the default-anchored radii against at least one foreign feature clearance `c_foreign`.
#[inline]
pub(crate) fn can_expand_any_clearance(
    active_w: Nm,
    active_clr: Nm,
    base_w: Nm,
    base_clr: Nm,
) -> bool {
    can_expand_track_clearance(active_w, active_clr, base_w, base_clr) || active_clr > base_clr
}

/// Returns `true` when `(active_w, active_clr)` can require strictly less track clearance than
/// the default-anchored radius `base_w/2 + max(c_foreign, base_clr)` against at least one foreign
/// feature clearance `c_foreign`.
#[inline]
pub(crate) fn can_shrink_track_clearance(
    active_w: Nm,
    active_clr: Nm,
    base_w: Nm,
    base_clr: Nm,
) -> bool {
    active_w.half_f64() + (active_clr.min(base_clr).0 as f64)
        < base_w.half_f64() + (base_clr.0 as f64)
}

/// Invoke `f` for every element in sorted, deduplicated slice `a` not present in sorted slice `b`.
#[inline]
fn for_each_sorted_diff(a: &[u32], mut b: &[u32], mut f: impl FnMut(u32)) {
    for &x in a {
        while let Some((&y, rest)) = b.split_first() {
            if y < x {
                b = rest;
            } else {
                break;
            }
        }
        if b.first() != Some(&x) {
            f(x);
        }
    }
}

/// Conservative integer-nanometer reach `(max_trace_w / 2 + max_clr) + ceil(pitch / sqrt(2))`
/// used to stamp [`PAD_EDGE_NEARBY`] and [`FIXED_EDGE_NEARBY`] around pad and fixed-copper edges.
#[inline]
pub(crate) fn edge_nearby_reach_nm(max_trace_w: Nm, max_clr: Nm, pitch: i64) -> f64 {
    max_trace_w.half_f64()
        + max_clr.0 as f64
        + ((pitch as f64) * std::f64::consts::FRAC_1_SQRT_2).ceil()
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) struct Cell {
    pub(crate) x: u32,
    pub(crate) y: u32,
    pub(crate) l: u8,
}

/// A resolved pad entry cell recorded during net routing for contact-only off-grid stub emission.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) struct ResolvedPadEntry {
    pub(crate) pad_idx: usize,
    pub(crate) cell_idx: usize,
    pub(crate) is_tier3: bool,
    pub(crate) stub_width: Nm,
}

/// An off-grid pad-entry or ripupable stub segment with its copper layer and emitted width.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) struct StubSegment {
    pub(crate) seg: Segment,
    pub(crate) layer: u8,
    pub(crate) width: Nm,
}

/// Snapped interior grid cells along a necked stub paired with its index into
/// [`NetRoute::stub_segments`] for lazy exact geometric conflict confirmation.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct NeckedStubCheck {
    pub(crate) stub_idx: usize,
    pub(crate) cells: Vec<usize>,
}

#[derive(Clone, Debug)]
pub(crate) struct NetRoute {
    pub(crate) net_id: NetId,
    /// Index into `GridEngine::rule_halos` for this net's `(trace_width, clearance)`.
    pub(crate) rule_idx: usize,
    /// Routed segment polylines: each polyline is a sequence of cells on paths connecting pads.
    pub(crate) paths: Vec<Vec<Cell>>,
    /// All cells occupied by tracks of this net (deduplicated).
    pub(crate) track_cells: Vec<usize>,
    /// All unit squares `(min_x, min_y, l)` occupied by `/` diagonal steps of this net (deduplicated).
    pub(crate) diag_slash_cells: Vec<usize>,
    /// All unit squares `(min_x, min_y, l)` occupied by `\` diagonal steps of this net (deduplicated).
    pub(crate) diag_bslash_cells: Vec<usize>,
    /// All `(x, y)` columns where this net placed a via (spanning layers).
    pub(crate) vias: Vec<(u32, u32, u8, u8)>,
    /// Contact-only off-grid pad stub segments emitted for this net.
    pub(crate) stub_segments: Vec<StubSegment>,
    /// Snapped interior grid cells along full-width `stub_segments` for O(1) PathFinder conflict checks.
    pub(crate) stub_check_cells: Vec<usize>,
    /// Snapped interior grid cells along necked (`stub.width < active_w`) stubs for lazy exact
    /// geometric conflict confirmation when `occ_track > 1`.
    pub(crate) necked_stub_checks: Vec<NeckedStubCheck>,
    /// Optional off-grid ripupable seeded vias `(position, diameter, l_lo, l_hi)`.
    pub(crate) seeded_vias: Vec<(Point, Nm, u8, u8)>,
    /// Original seeded geometry preserved verbatim if a ripupable net is never ripped up.
    pub(crate) seeded_geometry: Option<(Vec<Track>, Vec<Via>)>,
}

/// Shared 12-table directional & circular halo offset bundle used by both base-anchored
/// [`NetRuleHalos`] and pairwise outer [`PairwiseAnnulusHalos`].
pub(crate) struct HaloTable {
    pub(crate) tt: Vec<(i32, i32)>,
    pub(crate) tv: Vec<(i32, i32)>,
    pub(crate) vt: Vec<(i32, i32)>,
    pub(crate) vv: Vec<(i32, i32)>,
    pub(crate) slash_to_track: Vec<(i32, i32)>,
    pub(crate) track_to_slash: Vec<(i32, i32)>,
    pub(crate) bslash_to_track: Vec<(i32, i32)>,
    pub(crate) track_to_bslash: Vec<(i32, i32)>,
    pub(crate) slash_to_via: Vec<(i32, i32)>,
    pub(crate) via_to_slash: Vec<(i32, i32)>,
    pub(crate) bslash_to_via: Vec<(i32, i32)>,
    pub(crate) via_to_bslash: Vec<(i32, i32)>,
}

impl HaloTable {
    fn from_annuli(inner: (f64, f64, f64, f64), outer: (f64, f64, f64, f64), pitch_f: f64) -> Self {
        let (in_tt, in_tv, in_vt, in_vv) = inner;
        let (out_tt, out_tv, out_vt, out_vv) = outer;

        let tt = build_disk_annulus(in_tt, out_tt, pitch_f);
        let tv = build_disk_annulus(in_tv, out_tv, pitch_f);
        let vt = build_disk_annulus(in_vt, out_vt, pitch_f);
        let vv = build_disk_annulus(in_vv, out_vv, pitch_f);

        let slash_to_track = build_diag_to_point_annulus(in_tt, out_tt, pitch_f, true);
        let track_to_slash = invert_halo(&slash_to_track);
        let bslash_to_track = build_diag_to_point_annulus(in_tt, out_tt, pitch_f, false);
        let track_to_bslash = invert_halo(&bslash_to_track);

        let slash_to_via = build_diag_to_point_annulus(in_tv, out_tv, pitch_f, true);
        let bslash_to_via = build_diag_to_point_annulus(in_tv, out_tv, pitch_f, false);
        let via_to_slash = invert_halo(&build_diag_to_point_annulus(in_vt, out_vt, pitch_f, true));
        let via_to_bslash =
            invert_halo(&build_diag_to_point_annulus(in_vt, out_vt, pitch_f, false));

        Self {
            tt,
            tv,
            vt,
            vv,
            slash_to_track,
            track_to_slash,
            bslash_to_track,
            track_to_bslash,
            slash_to_via,
            via_to_slash,
            bslash_to_via,
            via_to_bslash,
        }
    }

    fn empty() -> Self {
        Self {
            tt: Vec::new(),
            tv: Vec::new(),
            vt: Vec::new(),
            vv: Vec::new(),
            slash_to_track: Vec::new(),
            track_to_slash: Vec::new(),
            bslash_to_track: Vec::new(),
            track_to_bslash: Vec::new(),
            slash_to_via: Vec::new(),
            via_to_slash: Vec::new(),
            bslash_to_via: Vec::new(),
            via_to_bslash: Vec::new(),
        }
    }

    fn track_is_empty(&self) -> bool {
        self.tt.is_empty()
            && self.vt.is_empty()
            && self.slash_to_track.is_empty()
            && self.bslash_to_track.is_empty()
            && self.via_to_slash.is_empty()
            && self.via_to_bslash.is_empty()
    }

    fn via_is_empty(&self) -> bool {
        self.tv.is_empty()
            && self.vv.is_empty()
            && self.slash_to_via.is_empty()
            && self.bslash_to_via.is_empty()
    }

    fn is_empty(&self) -> bool {
        self.track_is_empty() && self.via_is_empty()
    }

    fn heap_bytes(&self) -> usize {
        let entry = std::mem::size_of::<(i32, i32)>();
        (self.tt.capacity()
            + self.tv.capacity()
            + self.vt.capacity()
            + self.vv.capacity()
            + self.slash_to_track.capacity()
            + self.track_to_slash.capacity()
            + self.bslash_to_track.capacity()
            + self.track_to_bslash.capacity()
            + self.slash_to_via.capacity()
            + self.via_to_slash.capacity()
            + self.bslash_to_via.capacity()
            + self.via_to_bslash.capacity())
            * entry
    }
}

/// Precomputed default-anchored halo tables for a single distinct `(trace_width, clearance)` rule class.
///
/// Net `A` with `(w_A, c_A)` stamps permanently against the board default anchor `(base_w, base_c)`
/// using `anchor_c = max(c_A, base_c)`:
/// - `r_tt = w_A/2 + base_w/2 + anchor_c`
/// - `r_tv = w_A/2 + via_d/2 + anchor_c`
/// - `r_vt = via_d/2 + base_w/2 + anchor_c`
/// - `r_vv = via_d + anchor_c`
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
struct NetRuleKey {
    trace_width: Nm,
    clearance: Nm,
    via_diameter: Nm,
    via_drill: Nm,
}

pub(crate) struct NetRuleHalos {
    pub(crate) trace_width: Nm,
    pub(crate) clearance: Nm,
    pub(crate) via_diameter: Nm,
    pub(crate) via_drill: Nm,
    pub(crate) r_tt: f64,
    pub(crate) r_tv: f64,
    pub(crate) r_vt: f64,
    pub(crate) r_vv: f64,
    pub(crate) table: HaloTable,
    pub(crate) halo_via_drill: Vec<(i32, i32)>,
}

impl NetRuleHalos {
    fn new(
        rule: NetRuleKey,
        base: NetRuleKey,
        min_hole_clr: Nm,
        min_hole_to_hole: Nm,
        pitch_f: f64,
    ) -> Self {
        let anchor_c = rule.clearance.max(base.clearance).0 as f64;
        let hole_c = min_hole_clr.0.max(0) as f64;
        let h2h_c = min_hole_to_hole.0.max(0) as f64;
        let r_tt = rule.trace_width.half_f64() + base.trace_width.half_f64() + anchor_c;
        let r_tv = (rule.trace_width.half_f64() + base.via_diameter.half_f64() + anchor_c).max(
            if hole_c > 0.0 {
                rule.trace_width.half_f64() + base.via_drill.half_f64() + hole_c
            } else {
                0.0
            },
        );
        let r_vt = (rule.via_diameter.half_f64() + base.trace_width.half_f64() + anchor_c).max(
            if hole_c > 0.0 {
                rule.via_drill.half_f64() + base.trace_width.half_f64() + hole_c
            } else {
                0.0
            },
        );
        let r_vv = (rule.via_diameter.half_f64() + base.via_diameter.half_f64() + anchor_c)
            .max(if hole_c > 0.0 {
                (rule.via_diameter.half_f64() + base.via_drill.half_f64())
                    .max(rule.via_drill.half_f64() + base.via_diameter.half_f64())
                    + hole_c
            } else {
                0.0
            })
            .max(rule.via_drill.half_f64() + base.via_drill.half_f64() + h2h_c);
        let table = HaloTable::from_annuli((0.0, 0.0, 0.0, 0.0), (r_tt, r_tv, r_vt, r_vv), pitch_f);
        let mut halo_via_drill = build_disk_halo(rule.via_drill.0 as f64 + h2h_c, pitch_f);
        halo_via_drill.retain(|&(dx, dy)| dx != 0 || dy != 0);
        Self {
            trace_width: rule.trace_width,
            clearance: rule.clearance,
            via_diameter: rule.via_diameter,
            via_drill: rule.via_drill,
            r_tt,
            r_tv,
            r_vt,
            r_vv,
            table,
            halo_via_drill,
        }
    }

    fn heap_bytes(&self) -> usize {
        self.table.heap_bytes() + self.halo_via_drill.len() * std::mem::size_of::<(i32, i32)>()
    }
}

/// Pairwise clearance delta between an already-routed net `A` (permanently stamped at its
/// default-anchored radii `a.r_*`) and an active net `B` (`(b.trace_width, b.clearance)`).
///
/// Track/diagonal channels (`tt`, `vt`) and via channels (`tv`, `vv`) independently either expand
/// (`+1` on outer annulus `[r_anchor, req)`) or shrink (`-1` on exact deduplicated
/// `set_diff(anchor_cells(A), core_cells(A, B))`). Discrete lattice table emptiness is tracked
/// separately from continuous stub/seeded-via annulus presence so zero-offset discrete tables
/// skip lattice cell loops in `O(1)`.
pub(crate) struct PairwiseAnnulusHalos {
    pub(crate) add_table: HaloTable,
    pub(crate) add_table_is_empty: bool,
    pub(crate) add_stub_radii: (f64, f64, f64, f64),
    pub(crate) add_via_radii: (f64, f64, f64, f64),
    pub(crate) has_add_continuous: bool,
    pub(crate) sub_table: HaloTable,
    pub(crate) core_table: HaloTable,
    pub(crate) sub_track_table_is_empty: bool,
    pub(crate) sub_via_table_is_empty: bool,
    pub(crate) has_sub_continuous: bool,
    pub(crate) sub_stub_radii: (f64, f64, f64, f64),
    pub(crate) sub_via_radii: (f64, f64, f64, f64),
    pub(crate) core_stub_radii: (f64, f64, f64, f64),
    pub(crate) core_via_radii: (f64, f64, f64, f64),
}

impl PairwiseAnnulusHalos {
    fn new(
        a: &NetRuleHalos,
        b: &NetRuleHalos,
        min_hole_clr: Nm,
        min_hole_to_hole: Nm,
        pitch_f: f64,
    ) -> Self {
        let eff_c = a.clearance.max(b.clearance).0 as f64;
        let hole_c = min_hole_clr.0.max(0) as f64;
        let h2h_c = min_hole_to_hole.0.max(0) as f64;
        let req_tt = a.trace_width.half_f64() + b.trace_width.half_f64() + eff_c;
        let req_tv =
            (a.trace_width.half_f64() + b.via_diameter.half_f64() + eff_c).max(if hole_c > 0.0 {
                a.trace_width.half_f64() + b.via_drill.half_f64() + hole_c
            } else {
                0.0
            });
        let req_vt =
            (a.via_diameter.half_f64() + b.trace_width.half_f64() + eff_c).max(if hole_c > 0.0 {
                a.via_drill.half_f64() + b.trace_width.half_f64() + hole_c
            } else {
                0.0
            });
        let req_vv = (a.via_diameter.half_f64() + b.via_diameter.half_f64() + eff_c)
            .max(if hole_c > 0.0 {
                (a.via_diameter.half_f64() + b.via_drill.half_f64())
                    .max(a.via_drill.half_f64() + b.via_diameter.half_f64())
                    + hole_c
            } else {
                0.0
            })
            .max(a.via_drill.half_f64() + b.via_drill.half_f64() + h2h_c);

        let add_track = req_tt > a.r_tt + 1e-6;
        let add_via = req_tv > a.r_tv + 1e-6;
        let add_table = if add_track || add_via {
            HaloTable::from_annuli(
                (
                    if add_track { a.r_tt } else { 0.0 },
                    if add_via { a.r_tv } else { 0.0 },
                    if add_track { a.r_vt } else { 0.0 },
                    if add_via { a.r_vv } else { 0.0 },
                ),
                (
                    if add_track { req_tt } else { 0.0 },
                    if add_via { req_tv } else { 0.0 },
                    if add_track { req_vt } else { 0.0 },
                    if add_via { req_vv } else { 0.0 },
                ),
                pitch_f,
            )
        } else {
            HaloTable::empty()
        };
        let add_table_is_empty = add_table.is_empty();
        let add_stub_radii = (
            if add_track { a.r_tt } else { 0.0 },
            if add_track { req_tt } else { 0.0 },
            if add_via { a.r_tv } else { 0.0 },
            if add_via { req_tv } else { 0.0 },
        );
        let add_via_radii = (
            if add_track { a.r_vt } else { 0.0 },
            if add_track { req_vt } else { 0.0 },
            if add_via { a.r_vv } else { 0.0 },
            if add_via { req_vv } else { 0.0 },
        );
        let has_add_continuous = add_track || add_via;

        let sub_track = req_tt + 1e-6 < a.r_tt;
        let sub_via = req_tv + 1e-6 < a.r_tv;
        let (sub_table, core_table) = if sub_track || sub_via {
            let sub = HaloTable::from_annuli(
                (
                    if sub_track { req_tt } else { 0.0 },
                    if sub_via { req_tv } else { 0.0 },
                    if sub_track { req_vt } else { 0.0 },
                    if sub_via { req_vv } else { 0.0 },
                ),
                (
                    if sub_track { a.r_tt } else { 0.0 },
                    if sub_via { a.r_tv } else { 0.0 },
                    if sub_track { a.r_vt } else { 0.0 },
                    if sub_via { a.r_vv } else { 0.0 },
                ),
                pitch_f,
            );
            let core = HaloTable::from_annuli(
                (0.0, 0.0, 0.0, 0.0),
                (
                    if sub_track { req_tt } else { 0.0 },
                    if sub_via { req_tv } else { 0.0 },
                    if sub_track { req_vt } else { 0.0 },
                    if sub_via { req_vv } else { 0.0 },
                ),
                pitch_f,
            );
            (sub, core)
        } else {
            (HaloTable::empty(), HaloTable::empty())
        };
        let sub_track_table_is_empty = sub_table.track_is_empty();
        let sub_via_table_is_empty = sub_table.via_is_empty();
        let has_sub_continuous = sub_track || sub_via;
        let sub_stub_radii = (
            if sub_track { req_tt } else { 0.0 },
            if sub_track { a.r_tt } else { 0.0 },
            if sub_via { req_tv } else { 0.0 },
            if sub_via { a.r_tv } else { 0.0 },
        );
        let sub_via_radii = (
            if sub_track { req_vt } else { 0.0 },
            if sub_track { a.r_vt } else { 0.0 },
            if sub_via { req_vv } else { 0.0 },
            if sub_via { a.r_vv } else { 0.0 },
        );
        let core_stub_radii = (
            0.0,
            if sub_track { req_tt } else { 0.0 },
            0.0,
            if sub_via { req_tv } else { 0.0 },
        );
        let core_via_radii = (
            0.0,
            if sub_track { req_vt } else { 0.0 },
            0.0,
            if sub_via { req_vv } else { 0.0 },
        );

        Self {
            add_table,
            add_table_is_empty,
            add_stub_radii,
            add_via_radii,
            has_add_continuous,
            sub_table,
            core_table,
            sub_track_table_is_empty,
            sub_via_table_is_empty,
            has_sub_continuous,
            sub_stub_radii,
            sub_via_radii,
            core_stub_radii,
            core_via_radii,
        }
    }

    fn heap_bytes(&self) -> usize {
        self.add_table.heap_bytes() + self.sub_table.heap_bytes() + self.core_table.heap_bytes()
    }
}

/// Maximum supported number of 3D grid cells (`nx * ny * nl`).
const MAX_GRID_CELLS: u128 = 20_000_000;

#[derive(Copy, Clone, Debug)]
pub(crate) struct GridGeom {
    pub(crate) nx: u32,
    pub(crate) ny: u32,
    pub(crate) nl: u8,
    pub(crate) origin_x: i64,
    pub(crate) origin_y: i64,
    pub(crate) pitch: i64,
}

impl GridGeom {
    pub(crate) fn try_new(
        outline: Rect,
        layer_count: usize,
        pitch: Nm,
    ) -> Result<Self, RouteError> {
        let pitch_nm = pitch.0;
        if pitch_nm <= 0 {
            return Err(RouteError::InvalidBoard(
                "grid pitch must be positive".into(),
            ));
        }
        let width_nm = u128::try_from(i128::from(outline.max.x.0) - i128::from(outline.min.x.0))
            .map_err(|_| {
                RouteError::InvalidBoard("board outline width must be non-negative".into())
            })?;
        let height_nm = u128::try_from(i128::from(outline.max.y.0) - i128::from(outline.min.y.0))
            .map_err(|_| {
            RouteError::InvalidBoard("board outline height must be non-negative".into())
        })?;
        let pitch_u128 = pitch_nm as u128;
        let nx_u128 = (width_nm / pitch_u128) + 1;
        let ny_u128 = (height_nm / pitch_u128) + 1;
        let nl_u128 = layer_count as u128;
        let total = nx_u128
            .checked_mul(ny_u128)
            .and_then(|plane| plane.checked_mul(nl_u128));
        let (Ok(nx), Ok(ny), Ok(nl), Some(total)) = (
            u32::try_from(nx_u128),
            u32::try_from(ny_u128),
            u8::try_from(nl_u128),
            total,
        ) else {
            return Err(RouteError::Unsupported(format!(
                "grid dimensions {nx_u128}x{ny_u128}x{nl_u128} out of supported range"
            )));
        };
        if total == 0 || total > MAX_GRID_CELLS {
            return Err(RouteError::Unsupported(format!(
                "grid dimensions {nx}x{ny}x{nl} ({total} cells) out of supported range"
            )));
        }
        Ok(Self {
            nx,
            ny,
            nl,
            origin_x: outline.min.x.0,
            origin_y: outline.min.y.0,
            pitch: pitch_nm,
        })
    }

    #[inline]
    pub(crate) fn total_cells(self) -> usize {
        (self.nx as usize) * (self.ny as usize) * (self.nl as usize)
    }

    #[inline]
    pub(crate) fn idx(self, x: u32, y: u32, l: u8) -> usize {
        ((l as usize) * (self.ny as usize) + (y as usize)) * (self.nx as usize) + (x as usize)
    }

    #[inline]
    pub(crate) fn cell_of(self, idx: usize) -> Cell {
        let plane = (self.nx as usize) * (self.ny as usize);
        let l = (idx / plane) as u8;
        let rem = idx % plane;
        let y = (rem / (self.nx as usize)) as u32;
        let x = (rem % (self.nx as usize)) as u32;
        Cell { x, y, l }
    }

    #[inline]
    pub(crate) fn cell_point(self, x: u32, y: u32) -> Point {
        Point::nm(
            self.origin_x + (x as i64) * self.pitch,
            self.origin_y + (y as i64) * self.pitch,
        )
    }

    #[inline]
    pub(crate) fn snap_point(self, p: Point) -> (u32, u32) {
        let gx = ((p.x.0 - self.origin_x) as f64 / self.pitch as f64).round() as i64;
        let gy = ((p.y.0 - self.origin_y) as f64 / self.pitch as f64).round() as i64;
        (
            gx.clamp(0, self.nx as i64 - 1) as u32,
            gy.clamp(0, self.ny as i64 - 1) as u32,
        )
    }

    #[inline]
    pub(crate) fn offset_xy(self, x: u32, y: u32, dx: i32, dy: i32) -> Option<(u32, u32)> {
        let nx = x as i32 + dx;
        let ny = y as i32 + dy;
        if nx >= 0 && ny >= 0 && (nx as u32) < self.nx && (ny as u32) < self.ny {
            Some((nx as u32, ny as u32))
        } else {
            None
        }
    }

    /// Offset `(x, y)` to a valid diagonal unit square lower-left corner `(sx, sy)`
    /// requiring `sx + 1 < nx` and `sy + 1 < ny`.
    #[inline]
    pub(crate) fn offset_diag_xy(self, x: u32, y: u32, dx: i32, dy: i32) -> Option<(u32, u32)> {
        let sx = x as i32 + dx;
        let sy = y as i32 + dy;
        if sx >= 0 && sy >= 0 && (sx as u32) + 1 < self.nx && (sy as u32) + 1 < self.ny {
            Some((sx as u32, sy as u32))
        } else {
            None
        }
    }

    #[inline]
    pub(crate) fn bbox_cell_range(self, bbox: Rect, reach_nm: f64) -> (u32, u32, u32, u32) {
        let max_reach = (reach_nm + self.pitch as f64).ceil() as i64;
        let x0 = (bbox.min.x.0 - max_reach - self.origin_x)
            .div_euclid(self.pitch)
            .clamp(0, self.nx as i64 - 1) as u32;
        let x1 = ((bbox.max.x.0 + max_reach - self.origin_x).div_euclid(self.pitch) + 1)
            .clamp(0, self.nx as i64 - 1) as u32;
        let y0 = (bbox.min.y.0 - max_reach - self.origin_y)
            .div_euclid(self.pitch)
            .clamp(0, self.ny as i64 - 1) as u32;
        let y1 = ((bbox.max.y.0 + max_reach - self.origin_y).div_euclid(self.pitch) + 1)
            .clamp(0, self.ny as i64 - 1) as u32;
        (x0, x1, y0, y1)
    }
}

pub(crate) struct GridEngine<'a> {
    pub(crate) board: &'a Board,
    pub(crate) cfg: &'a GridConfig,
    pub(crate) geom: GridGeom,
    /// Shared reference-counted pad obstacles and pre-indexed net pad lists.
    pub(crate) pad_obstacles: PadObstacleGrid,
    /// Bit-packed static obstacle flags populated at base `board.rules.trace_width`.
    pub(crate) static_flags: Vec<u8>,
    /// Per-layer BVH of `tracks`-blocking keepouts for on-demand override & Tier-2 stub checks.
    pub(crate) track_keepout_trees: Vec<AabbTree>,
    /// Per-layer BVH of `vias`-blocking keepouts for on-demand per-net via override checks.
    pub(crate) via_keepout_trees: Vec<AabbTree>,
    /// Per-layer BVH of board pads for Tier-2 stub foreign-pad verification.
    pub(crate) pad_trees: Vec<AabbTree>,
    /// Precomputed **Exposed Thermal Pad** flags (`exposed_thermal_pads.len() == board.pads.len()`).
    pub(crate) exposed_thermal_pads: Vec<bool>,
    /// Pre-indexed non-rectangular outer board outline polygon (if any).
    pub(crate) outline_indexed: Option<IndexedPolygon<'a>>,
    /// Pre-indexed interior board cutouts (if any).
    pub(crate) cutouts_indexed: Vec<IndexedPolygon<'a>>,
    /// Board default trace width anchor (`board.rules.trace_width`) for inter-net stamping.
    pub(crate) base_w: Nm,
    /// Board default clearance anchor (`board.rules.clearance`) for inter-net stamping.
    pub(crate) base_c: Nm,
    /// Board default via outer diameter anchor (`board.rules.via_diameter`).
    pub(crate) base_v: Nm,
    /// Board default via drill diameter anchor (`board.rules.via_drill`).
    pub(crate) base_vdr: Nm,
    /// Maximum clearance across all nets (for conservative BVH query padding).
    pub(crate) max_clr: Nm,
    /// Cached default-anchored halos per distinct `(trace_width, clearance, via_diameter, via_drill)` rule class.
    pub(crate) rule_halos: Vec<NetRuleHalos>,
    /// Cached pairwise additive/subtractive deltas indexed `[rule_a][rule_b]`.
    pub(crate) pairwise_annuli: Vec<Vec<PairwiseAnnulusHalos>>,
    /// Precomputed halo offsets `(dx, dy)` (excluding `(0, 0)`) for same-net via drill overlap.
    pub(crate) halo_via_drill: Vec<(i32, i32)>,
    /// Present occupancy count for track placement at `idx`.
    pub(crate) occ_track: Vec<u16>,
    /// Present occupancy count for via placement at `idx`.
    pub(crate) occ_via: Vec<u16>,
    /// Present occupancy count for `/` diagonal steps in unit square `sq`.
    pub(crate) occ_diag_slash: Vec<u16>,
    /// Present occupancy count for `\` diagonal steps in unit square `sq`.
    pub(crate) occ_diag_bslash: Vec<u16>,
    /// Temporary additive (`+1`) outer-ring stamps recorded for exact rollback on net exit.
    pub(crate) temp_net_occ_t: Vec<u32>,
    pub(crate) temp_net_occ_v: Vec<u32>,
    pub(crate) temp_net_occ_slash: Vec<u32>,
    pub(crate) temp_net_occ_bslash: Vec<u32>,
    /// Temporary subtractive (`-1`) `anchor \ core` deltas recorded for exact rollback on net exit.
    pub(crate) temp_net_sub_t: Vec<u32>,
    pub(crate) temp_net_sub_v: Vec<u32>,
    pub(crate) temp_net_sub_slash: Vec<u32>,
    pub(crate) temp_net_sub_bslash: Vec<u32>,
    /// Reusable per-net stamping, core-set, and congestion scratch buffers (`Vec<u32>`).
    pub(crate) stamped_t: Vec<u32>,
    pub(crate) stamped_v: Vec<u32>,
    pub(crate) stamped_slash: Vec<u32>,
    pub(crate) stamped_bslash: Vec<u32>,
    pub(crate) core_t: Vec<u32>,
    pub(crate) core_v: Vec<u32>,
    pub(crate) core_slash: Vec<u32>,
    pub(crate) core_bslash: Vec<u32>,
    pub(crate) congested_cells: Vec<u32>,
    pub(crate) congested_diag: Vec<u32>,
    /// Accumulated PathFinder history cost at `idx` (tracks and vias).
    pub(crate) history: Vec<u32>,
    /// Accumulated PathFinder history cost for diagonal steps in unit square `sq`.
    pub(crate) history_diag: Vec<u32>,
    /// Reusable A* open-set binary heap (`HeapItem` packed to 16 B with `idx: u32`).
    pub(crate) heap: BinaryHeap<HeapItem>,
    /// Reusable A* scratch buffers (`parent` packed to `u32`, sentinel `u32::MAX`).
    pub(crate) g_score: Vec<u32>,
    pub(crate) parent: Vec<u32>,
    pub(crate) seen_gen: Vec<u32>,
    pub(crate) cur_gen: u32,
    /// Generation-stamped multi-pin tree membership table (`tree_gen[id] == tree_epoch`).
    pub(crate) tree_gen: Vec<u32>,
    pub(crate) tree_epoch: u32,
    /// Per-layer track disallow mask (`LayerRole::Jumper` always; `LayerRole::Power` unless opt-in).
    pub(crate) layer_track_disallowed: [bool; 256],
    /// Whether the board contains any NPTH oval slots (requiring exact capsule Signed Board Margin checks).
    pub(crate) has_npth_oval_slots: bool,
    /// Per-layer orthogonal/diagonal soft penalty for opt-in `LayerRole::Power` track fallback.
    pub(crate) layer_power_penalty_ortho: [u32; 256],
    pub(crate) layer_power_penalty_diag: [u32; 256],
    /// Precomputed `O(1)` pour-crossing penalty grid (ADR-0011).
    pub(crate) pour_penalties: PourPenaltyGrid,
    /// `O(1)` inner-plane **Anti-Pad** web proximity penalty grid (ADR-0009, ADR-0011).
    pub(crate) antipad_grid: AntipadWebGrid,
    /// Fixed copper obstacles (`locked_tracks`/`locked_vias` + non-ripupable existing copper).
    pub(crate) fixed_copper: FixedCopperObstacles,
    /// Sorted, deduplicated list of nets to skip during routing.
    pub(crate) skip_nets: Vec<NetId>,
    /// Pre-connected inner-layer **Plane Trunks** with resolved stackup layer indices.
    pub(crate) plane_trunks: Vec<IndexedPlaneTrunk>,
    /// Ripupable existing tracks from `RouteSeed` (non-empty only when `allow_ripup == true`).
    pub(crate) ripup_tracks: Vec<Track>,
    /// Ripupable existing vias from `RouteSeed` (non-empty only when `allow_ripup == true`).
    pub(crate) ripup_vias: Vec<Via>,
    /// Cumulative non-stale A* heap pops across PathFinder iterations.
    pub(crate) pops: u64,
    /// Cumulative A* heap pushes across PathFinder iterations.
    pub(crate) pushes: u64,
    /// Cumulative net rip-ups (`routes[ni].take()`) across PathFinder iterations.
    pub(crate) ripups: u64,
    /// Deterministic counter of initial A* heap seeds pushed across `astar_search_to_tree` calls.
    #[cfg(test)]
    pub(crate) total_astar_heap_seeds: u64,
    /// Deterministic counter of `apply_annular_net_deltas` invocations that entered the route loop.
    #[cfg(test)]
    pub(crate) total_annular_delta_calls: u64,
    /// Deterministic counter of lattice cell scans executed inside `apply_annular_net_deltas`.
    #[cfg(test)]
    pub(crate) total_annular_lattice_scans: u64,
    /// Deterministic counter of `collect_route_halo_cells` calls inside `apply_annular_net_deltas`.
    #[cfg(test)]
    pub(crate) total_annular_collect_calls: u64,
    /// Deterministic counter of subtraction core-set collections inside `apply_annular_net_deltas`.
    #[cfg(test)]
    pub(crate) total_sub_core_scans: u64,
}

impl<'a> GridEngine<'a> {
    #[cfg(test)]
    pub(crate) fn new(board: &'a Board, cfg: &'a GridConfig) -> Result<Self, RouteError> {
        Self::new_seeded(board, cfg, &RouteSeed::default())
    }

    pub(crate) fn new_seeded(
        board: &'a Board,
        cfg: &'a GridConfig,
        seed: &RouteSeed,
    ) -> Result<Self, RouteError> {
        let geom = GridGeom::try_new(board.outline, board.layers.len(), cfg.pitch)?;
        let pitch = geom.pitch;
        let nl = geom.nl;
        let total = geom.total_cells();

        // Anchor permanently at board defaults (`rules.trace_width`, `rules.clearance`) so narrow or
        // tighter-clearance nets never pull down the anchor for default nets.
        let base_w = board.rules.trace_width;
        let base_c = board.rules.clearance;
        let base_v = board.rules.via_diameter;
        let base_vdr = board.rules.via_drill;
        let min_hole_clr = board.rules.effective_min_hole_clearance();
        let min_hole_to_hole = board.rules.effective_min_hole_to_hole();
        let base_rule = NetRuleKey {
            trace_width: base_w,
            clearance: base_c,
            via_diameter: base_v,
            via_drill: base_vdr,
        };
        let mut max_w = base_w;
        let mut max_clr = base_c.max(min_hole_clr).max(min_hole_to_hole);
        let mut distinct_rules: Vec<NetRuleKey> = vec![base_rule];
        for net in &board.nets {
            let key = NetRuleKey {
                trace_width: board.effective_trace_width(net.id),
                clearance: board.effective_clearance(Some(net.id), Some(net.id)),
                via_diameter: board.effective_via_diameter(net.id),
                via_drill: board.effective_via_drill(net.id),
            };
            max_w = max_w.max(key.trace_width);
            max_clr = max_clr.max(key.clearance);
            if !distinct_rules.contains(&key) {
                distinct_rules.push(key);
            }
        }
        let min_clr_floor = board.rules.effective_min_clearance();
        for pad in &board.pads {
            if let Some(c) = pad.clearance {
                max_clr = max_clr.max(c.max(min_clr_floor));
            }
        }
        let pitch_f = pitch as f64;

        let rule_halos: Vec<NetRuleHalos> = distinct_rules
            .iter()
            .map(|&rule| {
                NetRuleHalos::new(rule, base_rule, min_hole_clr, min_hole_to_hole, pitch_f)
            })
            .collect();
        let pairwise_annuli: Vec<Vec<PairwiseAnnulusHalos>> = rule_halos
            .iter()
            .map(|a| {
                rule_halos
                    .iter()
                    .map(|b| {
                        PairwiseAnnulusHalos::new(a, b, min_hole_clr, min_hole_to_hole, pitch_f)
                    })
                    .collect()
            })
            .collect();

        let halo_via_drill = rule_halos[0].halo_via_drill.clone();

        // Build per-layer BVHs for tracks-blocking and vias-blocking keepouts and pads.
        let mut ko_entries_by_layer: Vec<Vec<AabbEntry>> = vec![Vec::new(); nl as usize];
        let mut via_ko_entries_by_layer: Vec<Vec<AabbEntry>> = vec![Vec::new(); nl as usize];
        for (ki, ko) in board.keepouts.iter().enumerate() {
            if !(ko.restrictions.tracks || ko.restrictions.vias) {
                continue;
            }
            let entry = AabbEntry {
                bbox: ko.rect,
                index: ki as u32,
            };
            for l in 0..nl {
                if ko.layers.contains(board.layers[l as usize].id) {
                    if ko.restrictions.tracks {
                        ko_entries_by_layer[l as usize].push(entry);
                    }
                    if ko.restrictions.vias {
                        via_ko_entries_by_layer[l as usize].push(entry);
                    }
                }
            }
        }
        let track_keepout_trees: Vec<AabbTree> = ko_entries_by_layer
            .into_iter()
            .map(AabbTree::build)
            .collect();
        let via_keepout_trees: Vec<AabbTree> = via_ko_entries_by_layer
            .into_iter()
            .map(AabbTree::build)
            .collect();

        let mut pad_entries_by_layer: Vec<Vec<AabbEntry>> = vec![Vec::new(); nl as usize];
        for (pi, pad) in board.pads.iter().enumerate() {
            let flashed_entry = AabbEntry {
                bbox: pad.total_bbox(),
                index: pi as u32,
            };
            let drill_entry = pad.drill_bbox().map(|dbb| AabbEntry {
                bbox: dbb,
                index: pi as u32,
            });
            for l in 0..nl {
                if pad.layers.contains(board.layers[l as usize].id) {
                    pad_entries_by_layer[l as usize].push(flashed_entry);
                } else if let Some(de) = drill_entry {
                    pad_entries_by_layer[l as usize].push(de);
                }
            }
        }
        let pad_trees: Vec<AabbTree> = pad_entries_by_layer
            .into_iter()
            .map(AabbTree::build)
            .collect();

        let outline_indexed = board.outline_polygon.as_ref().map(IndexedPolygon::new);
        let cutouts_indexed: Vec<IndexedPolygon<'a>> =
            board.cutouts.iter().map(IndexedPolygon::new).collect();

        let pad_obstacles = PadObstacleGrid::new(geom, board)?;

        // Configure per-layer track disallowance and opt-in Power-layer fallback penalty (ADR-0009).
        let mut layer_track_disallowed = [false; 256];
        let mut layer_power_penalty_ortho = [0u32; 256];
        let mut layer_power_penalty_diag = [0u32; 256];
        let power_diag = if cfg.ortho_cost > 0 {
            ((u64::from(POWER_LAYER_TRACK_COST_ORTHO) * u64::from(cfg.diag_cost))
                / u64::from(cfg.ortho_cost)) as u32
        } else {
            POWER_LAYER_TRACK_COST_ORTHO
        };
        for l in 0..nl {
            match board.layers[l as usize].role {
                LayerRole::Signal | LayerRole::Mixed => {}
                LayerRole::Jumper => {
                    layer_track_disallowed[l as usize] = true;
                }
                LayerRole::Power => {
                    if seed.allow_power_layer_tracks {
                        layer_power_penalty_ortho[l as usize] = POWER_LAYER_TRACK_COST_ORTHO;
                        layer_power_penalty_diag[l as usize] = power_diag;
                    } else {
                        layer_track_disallowed[l as usize] = true;
                    }
                }
            }
        }

        // Partition seed copper into fixed obstacles vs. ripupable existing routes.
        let mut skip_nets = seed.skip_nets.clone();
        skip_nets.sort_unstable();
        skip_nets.dedup();

        let mut fixed_tracks = seed.locked_tracks.clone();
        let mut fixed_vias = seed.locked_vias.clone();
        let mut ripup_tracks = Vec::new();
        let mut ripup_vias = Vec::new();

        if !seed.allow_ripup {
            fixed_tracks.extend(seed.existing_tracks.iter().cloned());
            fixed_vias.extend(seed.existing_vias.iter().cloned());
        } else {
            for tr in &seed.existing_tracks {
                let is_skipped = skip_nets.binary_search(&tr.net).is_ok();
                let is_routable_net = pad_obstacles.pad_indices(tr.net).len() >= 2;
                if is_skipped || !is_routable_net {
                    fixed_tracks.push(tr.clone());
                } else {
                    ripup_tracks.push(tr.clone());
                }
            }
            for v in &seed.existing_vias {
                let is_skipped = skip_nets.binary_search(&v.net).is_ok();
                let is_routable_net = pad_obstacles.pad_indices(v.net).len() >= 2;
                if is_skipped || !is_routable_net {
                    fixed_vias.push(v.clone());
                } else {
                    ripup_vias.push(v.clone());
                }
            }
        }

        let mut plane_trunks = Vec::with_capacity(seed.plane_trunks.len());
        for pt in &seed.plane_trunks {
            let layer_idx = resolve_layer_index(board, pt.layer)?;
            plane_trunks.push(IndexedPlaneTrunk {
                trunk: pt.clone(),
                layer_idx,
            });
        }

        let antipad_grid = AntipadWebGrid::new(geom, board, cfg, &fixed_vias);
        let fixed_copper = FixedCopperObstacles::new(geom, board, fixed_tracks, fixed_vias)?;
        let pour_penalties = PourPenaltyGrid::new(geom, board, cfg);

        let exposed_thermal_pads = board.exposed_thermal_pad_flags();

        let mut engine = Self {
            board,
            cfg,
            geom,
            pad_obstacles,
            static_flags: vec![0; total],
            track_keepout_trees,
            via_keepout_trees,
            pad_trees,
            exposed_thermal_pads,
            outline_indexed,
            cutouts_indexed,
            base_w,
            base_c,
            base_v,
            base_vdr,
            max_clr,
            rule_halos,
            pairwise_annuli,
            halo_via_drill,
            occ_track: vec![0; total],
            occ_via: vec![0; total],
            occ_diag_slash: vec![0; total],
            occ_diag_bslash: vec![0; total],
            temp_net_occ_t: Vec::new(),
            temp_net_occ_v: Vec::new(),
            temp_net_occ_slash: Vec::new(),
            temp_net_occ_bslash: Vec::new(),
            temp_net_sub_t: Vec::new(),
            temp_net_sub_v: Vec::new(),
            temp_net_sub_slash: Vec::new(),
            temp_net_sub_bslash: Vec::new(),
            stamped_t: Vec::new(),
            stamped_v: Vec::new(),
            stamped_slash: Vec::new(),
            stamped_bslash: Vec::new(),
            core_t: Vec::new(),
            core_v: Vec::new(),
            core_slash: Vec::new(),
            core_bslash: Vec::new(),
            congested_cells: Vec::new(),
            congested_diag: Vec::new(),
            history: vec![0; total],
            history_diag: vec![0; total],
            heap: BinaryHeap::new(),
            g_score: vec![u32::MAX; total],
            parent: vec![u32::MAX; total],
            seen_gen: vec![0; total],
            cur_gen: 0,
            tree_gen: vec![0; total],
            tree_epoch: 0,
            layer_track_disallowed,
            has_npth_oval_slots: board.pads.iter().any(pcb_core::Pad::is_npth_oval_slot),
            layer_power_penalty_ortho,
            layer_power_penalty_diag,
            pour_penalties,
            antipad_grid,
            fixed_copper,
            skip_nets,
            plane_trunks,
            ripup_tracks,
            ripup_vias,
            pops: 0,
            pushes: 0,
            ripups: 0,
            #[cfg(test)]
            total_astar_heap_seeds: 0,
            #[cfg(test)]
            total_annular_delta_calls: 0,
            #[cfg(test)]
            total_annular_lattice_scans: 0,
            #[cfg(test)]
            total_annular_collect_calls: 0,
            #[cfg(test)]
            total_sub_core_scans: 0,
        };

        // Populate static_flags at base `board.rules.trace_width` (not global max_trace_w),
        // plus `PAD_EDGE_NEARBY` / `FIXED_EDGE_NEARBY` proximity bits at `(max_w, max_clr)`.
        engine.populate_static_obstacles(board.rules.trace_width, base_v, max_w, max_clr);
        engine.fixed_copper.stamp_drill_overlap_static_flags(
            engine.geom,
            engine.board,
            &mut engine.static_flags,
        );
        engine.fixed_copper.stamp_edge_nearby_static_flags(
            engine.geom,
            max_w,
            max_clr,
            &mut engine.static_flags,
        );
        Ok(engine)
    }

    #[inline]
    pub(crate) fn next_tree_epoch(&mut self) -> u32 {
        self.tree_epoch = self.tree_epoch.wrapping_add(1);
        if self.tree_epoch == 0 {
            self.tree_gen.fill(0);
            self.tree_epoch = 1;
        }
        self.tree_epoch
    }

    #[inline]
    pub(crate) fn rule_index_for_net(&self, net_id: NetId) -> usize {
        let w = self.board.effective_trace_width(net_id);
        let c = self.board.effective_clearance(Some(net_id), Some(net_id));
        let vd = self.board.effective_via_diameter(net_id);
        let vdr = self.board.effective_via_drill(net_id);
        self.rule_halos
            .iter()
            .position(|r| {
                r.trace_width == w && r.clearance == c && r.via_diameter == vd && r.via_drill == vdr
            })
            .unwrap_or(0)
    }

    #[inline]
    pub(crate) fn needs_pairwise_delta(&self, rule_idx: usize) -> bool {
        let r = &self.rule_halos[rule_idx];
        r.trace_width != self.base_w || r.clearance != self.base_c || r.via_diameter != self.base_v
    }

    #[inline]
    pub(crate) fn is_static_track_blocked(&self, idx: usize) -> bool {
        (self.static_flags[idx] & STATIC_TRACK_BLOCKED) != 0
    }

    #[inline]
    pub(crate) fn is_static_via_blocked(&self, idx: usize) -> bool {
        (self.static_flags[idx] & STATIC_VIA_BLOCKED) != 0
    }

    #[inline]
    pub(crate) fn is_static_diag_blocked(&self, sq: usize, is_slash: bool) -> bool {
        let mask = if is_slash {
            STATIC_DIAG_SLASH_BLOCKED
        } else {
            STATIC_DIAG_BSLASH_BLOCKED
        };
        (self.static_flags[sq] & mask) != 0
    }

    #[inline]
    pub(crate) fn is_static_ortho_blocked(&self, edge_idx: usize, is_east: bool) -> bool {
        let mask = if is_east {
            STATIC_ORTHO_E_BLOCKED
        } else {
            STATIC_ORTHO_N_BLOCKED
        };
        (self.static_flags[edge_idx] & mask) != 0
    }

    /// Per-net static track-cell blocking check (board edges/cutouts + `tracks`-blocking keepouts).
    ///
    /// Uses `static_flags` in `O(1)` when `active_w == board.rules.trace_width`, and runs
    /// monotonicity-filtered on-demand `pcb_core::spatial` checks for wider or neckdown nets.
    #[inline]
    pub(crate) fn is_track_cell_statically_blocked(
        &self,
        x: u32,
        y: u32,
        l: u8,
        idx: usize,
        active_w: Nm,
    ) -> bool {
        if self.layer_track_disallowed[l as usize] {
            return true;
        }
        let base_flag = self.is_static_track_blocked(idx);
        let base_w = self.board.rules.trace_width;
        if active_w == base_w {
            return base_flag;
        }
        if active_w > base_w {
            if base_flag {
                return true;
            }
        } else if !base_flag {
            return false;
        }
        let pt = self.cell_point(x, y);
        let half_t = active_w.half_f64();
        let edge_t = self.board.rules.edge_clearance.0 as f64 + half_t;
        let margin = if self.outline_indexed.is_none()
            && self.cutouts_indexed.is_empty()
            && !self.has_npth_oval_slots
        {
            point_to_outline_margin_nm(pt, self.board.outline)
        } else {
            point_to_indexed_board_margin_closest_nm(
                pt,
                self.board,
                self.outline_indexed.as_ref(),
                &self.cutouts_indexed,
            )
            .margin_nm
        };
        if margin < edge_t {
            return true;
        }
        let q = Rect::from_center_size(pt, active_w + Nm(4), active_w + Nm(4));
        self.track_keepout_trees[l as usize]
            .query_while(q, |ki| {
                let ko = &self.board.keepouts[ki as usize];
                if point_to_keepout_distance_nm(pt, ko) < half_t {
                    ControlFlow::Break(())
                } else {
                    ControlFlow::Continue(())
                }
            })
            .is_break()
    }

    /// Per-net static via-cell blocking check (board edges/cutouts, `vias`-blocking keepouts,
    /// drilled-pad barrel overlap, SMD via-in-pad disallow, and fixed-via drill overlap).
    ///
    /// Uses `static_flags` in `O(1)` when `active_via_d == board.rules.via_diameter` and
    /// `active_via_drill == board.rules.via_drill`, and runs monotonicity-filtered on-demand
    /// exact checks otherwise.
    #[inline]
    pub(crate) fn is_via_cell_statically_blocked(
        &self,
        x: u32,
        y: u32,
        l: u8,
        idx: usize,
        active_via_d: Nm,
        active_via_drill: Nm,
    ) -> bool {
        let base_flag = self.is_static_via_blocked(idx);
        let base_v = self.base_v;
        let base_vdr = self.base_vdr;
        if active_via_d == base_v && active_via_drill == base_vdr {
            return base_flag;
        }
        if active_via_d >= base_v && active_via_drill >= base_vdr && base_flag {
            return true;
        }
        if active_via_d <= base_v && active_via_drill <= base_vdr && !base_flag {
            return false;
        }
        let pt = self.cell_point(x, y);
        let half_v = active_via_d.half_f64();
        let edge_v = self.board.rules.edge_clearance.0 as f64 + half_v;
        let margin = if self.outline_indexed.is_none()
            && self.cutouts_indexed.is_empty()
            && !self.has_npth_oval_slots
        {
            point_to_outline_margin_nm(pt, self.board.outline)
        } else {
            point_to_indexed_board_margin_closest_nm(
                pt,
                self.board,
                self.outline_indexed.as_ref(),
                &self.cutouts_indexed,
            )
            .margin_nm
        };
        if margin < edge_v {
            return true;
        }
        let q_via = Rect::from_center_size(pt, active_via_d + Nm(4), active_via_d + Nm(4));
        if self.via_keepout_trees[l as usize]
            .query_while(q_via, |ki| {
                let ko = &self.board.keepouts[ki as usize];
                if point_to_keepout_distance_nm(pt, ko) < half_v {
                    ControlFlow::Break(())
                } else {
                    ControlFlow::Continue(())
                }
            })
            .is_break()
        {
            return true;
        }
        let pad_reach = active_via_d.max(active_via_drill) + Nm(4);
        let q_pad = Rect::from_center_size(pt, pad_reach, pad_reach);
        let layer_id = self.board.layers[l as usize].id;
        if self.pad_trees[l as usize]
            .query_while(q_pad, |pi| {
                let pad = &self.board.pads[pi as usize];
                if pcb_core::distance::via_drill_to_pad_drill_separation_nm(
                    pt,
                    active_via_drill,
                    pad,
                )
                .is_some_and(|(sep, _)| sep < 1.0)
                {
                    return ControlFlow::Break(());
                }
                if pad.is_smd()
                    && !self.board.allows_via_in_pad(
                        pad,
                        self.exposed_thermal_pads[pi as usize],
                        None,
                    )
                    && pad.layers.contains(layer_id)
                    && pcb_core::distance::point_to_pad_distance_nm(pt, pad) < half_v + 1.0
                {
                    return ControlFlow::Break(());
                }
                ControlFlow::Continue(())
            })
            .is_break()
        {
            return true;
        }
        self.fixed_copper.has_drill_overlap(pt, l, active_via_drill)
    }

    /// Combined static + pad + fixed-copper via-blocking check for `(x, y, l)`.
    #[expect(
        clippy::too_many_arguments,
        reason = "hot-loop predicate avoids struct packing overhead across A* and Plane Trunk entry scans"
    )]
    #[inline]
    pub(crate) fn is_via_cell_blocked(
        &self,
        x: u32,
        y: u32,
        l: u8,
        idx: usize,
        active_net: NetId,
        active_via_d: Nm,
        active_via_drill: Nm,
        active_clr: Nm,
    ) -> bool {
        self.is_via_cell_statically_blocked(x, y, l, idx, active_via_d, active_via_drill)
            || self.pad_obstacles.is_via_blocked(
                self.geom,
                self.board,
                &self.pad_trees,
                self.max_clr,
                idx,
                active_net,
                active_via_d,
                active_clr,
            )
            || self.fixed_copper.is_via_blocked(
                self.geom,
                self.board,
                idx,
                active_net,
                active_via_d,
                active_clr,
            )
    }

    /// Per-net static diagonal-edge blocking check (non-rectangular board edges/cutouts +
    /// `tracks`-blocking keepouts).
    #[inline]
    pub(crate) fn is_diag_statically_blocked(
        &self,
        sx: u32,
        sy: u32,
        l: u8,
        sq: usize,
        is_slash: bool,
        active_w: Nm,
    ) -> bool {
        if self.layer_track_disallowed[l as usize] {
            return true;
        }
        let base_flag = self.is_static_diag_blocked(sq, is_slash);
        let base_w = self.board.rules.trace_width;
        if active_w == base_w {
            return base_flag;
        }
        if active_w > base_w {
            if base_flag {
                return true;
            }
        } else if !base_flag {
            return false;
        }
        let seg = if is_slash {
            Segment::new(self.cell_point(sx, sy), self.cell_point(sx + 1, sy + 1))
        } else {
            Segment::new(self.cell_point(sx + 1, sy), self.cell_point(sx, sy + 1))
        };
        let half_t = active_w.half_f64();
        let edge_t = self.board.rules.edge_clearance.0 as f64 + half_t;
        if (self.outline_indexed.is_some()
            || !self.cutouts_indexed.is_empty()
            || self.has_npth_oval_slots)
            && !self.is_segment_board_margin_at_least(seg, edge_t)
        {
            return true;
        }
        let q = seg
            .bbox()
            .expand_saturating(Nm(active_w.half_ceil().0.saturating_add(4)));
        self.track_keepout_trees[l as usize]
            .query_while(q, |ki| {
                let ko = &self.board.keepouts[ki as usize];
                if segment_to_keepout_distance_nm(seg, ko) < half_t {
                    ControlFlow::Break(())
                } else {
                    ControlFlow::Continue(())
                }
            })
            .is_break()
    }

    /// Per-net static orthogonal-edge blocking check (non-rectangular board edges/cutouts +
    /// `tracks`-blocking keepouts), mirroring [`Self::is_diag_statically_blocked`].
    #[inline]
    pub(crate) fn is_ortho_statically_blocked(
        &self,
        ex: u32,
        ey: u32,
        l: u8,
        edge_idx: usize,
        is_east: bool,
        active_w: Nm,
    ) -> bool {
        if self.layer_track_disallowed[l as usize] {
            return true;
        }
        let base_flag = self.is_static_ortho_blocked(edge_idx, is_east);
        let base_w = self.board.rules.trace_width;
        match active_w.cmp(&base_w) {
            Ordering::Equal => return base_flag,
            Ordering::Greater if base_flag => return true,
            Ordering::Less if !base_flag => return false,
            _ => {}
        }
        let seg = if is_east {
            Segment::new(self.cell_point(ex, ey), self.cell_point(ex + 1, ey))
        } else {
            Segment::new(self.cell_point(ex, ey), self.cell_point(ex, ey + 1))
        };
        let half_t = active_w.half_f64();
        let edge_t = self.board.rules.edge_clearance.0 as f64 + half_t;
        if (self.outline_indexed.is_some()
            || !self.cutouts_indexed.is_empty()
            || self.has_npth_oval_slots)
            && !self.is_segment_board_margin_at_least(seg, edge_t)
        {
            return true;
        }
        let q = seg
            .bbox()
            .expand_saturating(Nm(active_w.half_ceil().0.saturating_add(4)));
        self.track_keepout_trees[l as usize]
            .query_while(q, |ki| {
                let ko = &self.board.keepouts[ki as usize];
                if segment_to_keepout_distance_nm(seg, ko) < half_t {
                    ControlFlow::Break(())
                } else {
                    ControlFlow::Continue(())
                }
            })
            .is_break()
    }

    /// BVH-accelerated check that `segment_to_board_margin_nm(seg, board) >= min_margin_nm`.
    pub(crate) fn is_segment_board_margin_at_least(
        &self,
        seg: Segment,
        min_margin_nm: f64,
    ) -> bool {
        if self.outline_indexed.is_none()
            && self.cutouts_indexed.is_empty()
            && !self.has_npth_oval_slots
        {
            return segment_to_outline_margin_nm(seg, self.board.outline) >= min_margin_nm;
        }
        let ma = point_to_indexed_board_margin_closest_nm(
            seg.start,
            self.board,
            self.outline_indexed.as_ref(),
            &self.cutouts_indexed,
        )
        .margin_nm;
        if ma < min_margin_nm {
            return false;
        }
        let mb = point_to_indexed_board_margin_closest_nm(
            seg.end,
            self.board,
            self.outline_indexed.as_ref(),
            &self.cutouts_indexed,
        )
        .margin_nm;
        if mb < min_margin_nm {
            return false;
        }
        let pad = Nm((min_margin_nm.ceil() as i64).max(0).saturating_add(2));
        let q = seg.bbox().expand(pad);
        for bpoly in self.outline_indexed.iter().chain(&self.cutouts_indexed) {
            let hit = bpoly
                .query_edges_while(q, |edge| {
                    if segment_to_segment_distance_nm(seg, edge) < min_margin_nm {
                        ControlFlow::Break(())
                    } else {
                        ControlFlow::Continue(())
                    }
                })
                .is_break();
            if hit {
                return false;
            }
        }
        if self.has_npth_oval_slots {
            for p in &self.board.pads {
                if p.is_npth_oval_slot()
                    && p.drill_bbox().is_some_and(|dbb| q.intersects(dbb))
                    && pcb_core::distance::segment_to_pad_drill_distance_nm(seg, p)
                        .is_some_and(|d| d < min_margin_nm)
                {
                    return false;
                }
            }
        }
        true
    }

    /// Deterministic structural heap usage across all owned buffers in bytes.
    pub(crate) fn heap_bytes(&self) -> usize {
        let rule_halos_bytes: usize = self.rule_halos.iter().map(NetRuleHalos::heap_bytes).sum();
        let annuli_outer_bytes: usize = self.pairwise_annuli.capacity()
            * std::mem::size_of::<Vec<PairwiseAnnulusHalos>>()
            + self
                .pairwise_annuli
                .iter()
                .map(|row| row.capacity() * std::mem::size_of::<PairwiseAnnulusHalos>())
                .sum::<usize>();
        let annuli_bytes: usize = self
            .pairwise_annuli
            .iter()
            .flat_map(|row| row.iter())
            .map(PairwiseAnnulusHalos::heap_bytes)
            .sum();
        let keepout_trees_bytes: usize = self.track_keepout_trees.capacity()
            * std::mem::size_of::<AabbTree>()
            + self
                .track_keepout_trees
                .iter()
                .map(AabbTree::heap_bytes)
                .sum::<usize>();
        let pad_trees_bytes: usize = self.pad_trees.capacity() * std::mem::size_of::<AabbTree>()
            + self
                .pad_trees
                .iter()
                .map(AabbTree::heap_bytes)
                .sum::<usize>();
        let outline_bytes = self
            .outline_indexed
            .as_ref()
            .map_or(0, IndexedPolygon::heap_bytes);
        let cutouts_bytes: usize = self.cutouts_indexed.capacity()
            * std::mem::size_of::<IndexedPolygon<'a>>()
            + self
                .cutouts_indexed
                .iter()
                .map(IndexedPolygon::heap_bytes)
                .sum::<usize>();

        self.pad_obstacles.heap_bytes()
            + self.static_flags.capacity() * std::mem::size_of::<u8>()
            + self.rule_halos.capacity() * std::mem::size_of::<NetRuleHalos>()
            + rule_halos_bytes
            + annuli_outer_bytes
            + annuli_bytes
            + keepout_trees_bytes
            + pad_trees_bytes
            + outline_bytes
            + cutouts_bytes
            + self.halo_via_drill.capacity() * std::mem::size_of::<(i32, i32)>()
            + self.occ_track.capacity() * std::mem::size_of::<u16>()
            + self.occ_via.capacity() * std::mem::size_of::<u16>()
            + self.occ_diag_slash.capacity() * std::mem::size_of::<u16>()
            + self.occ_diag_bslash.capacity() * std::mem::size_of::<u16>()
            + self.temp_net_occ_t.capacity() * std::mem::size_of::<u32>()
            + self.temp_net_occ_v.capacity() * std::mem::size_of::<u32>()
            + self.temp_net_occ_slash.capacity() * std::mem::size_of::<u32>()
            + self.temp_net_occ_bslash.capacity() * std::mem::size_of::<u32>()
            + self.temp_net_sub_t.capacity() * std::mem::size_of::<u32>()
            + self.temp_net_sub_v.capacity() * std::mem::size_of::<u32>()
            + self.temp_net_sub_slash.capacity() * std::mem::size_of::<u32>()
            + self.temp_net_sub_bslash.capacity() * std::mem::size_of::<u32>()
            + self.stamped_t.capacity() * std::mem::size_of::<u32>()
            + self.stamped_v.capacity() * std::mem::size_of::<u32>()
            + self.stamped_slash.capacity() * std::mem::size_of::<u32>()
            + self.stamped_bslash.capacity() * std::mem::size_of::<u32>()
            + self.core_t.capacity() * std::mem::size_of::<u32>()
            + self.core_v.capacity() * std::mem::size_of::<u32>()
            + self.core_slash.capacity() * std::mem::size_of::<u32>()
            + self.core_bslash.capacity() * std::mem::size_of::<u32>()
            + self.congested_cells.capacity() * std::mem::size_of::<u32>()
            + self.congested_diag.capacity() * std::mem::size_of::<u32>()
            + self.history.capacity() * std::mem::size_of::<u32>()
            + self.history_diag.capacity() * std::mem::size_of::<u32>()
            + self.heap.capacity() * std::mem::size_of::<HeapItem>()
            + self.g_score.capacity() * std::mem::size_of::<u32>()
            + self.parent.capacity() * std::mem::size_of::<u32>()
            + self.seen_gen.capacity() * std::mem::size_of::<u32>()
            + self.tree_gen.capacity() * std::mem::size_of::<u32>()
            + self.pour_penalties.heap_bytes()
            + self.antipad_grid.heap_bytes()
            + self.fixed_copper.heap_bytes()
    }

    #[inline]
    pub(crate) fn idx(&self, x: u32, y: u32, l: u8) -> usize {
        self.geom.idx(x, y, l)
    }

    #[inline]
    pub(crate) fn cell_of(&self, idx: usize) -> Cell {
        self.geom.cell_of(idx)
    }

    #[inline]
    pub(crate) fn cell_point(&self, x: u32, y: u32) -> Point {
        self.geom.cell_point(x, y)
    }

    #[inline]
    pub(crate) fn snap_point(&self, p: Point) -> (u32, u32) {
        self.geom.snap_point(p)
    }

    /// Stamp (+1) or unstamp (-1) a routed net's base-anchored clearance halos into the
    /// PathFinder occupancy grids using its per-net `(trace_width, clearance)` halo table.
    pub(crate) fn stamp_net(&mut self, route: &NetRoute, delta: i32) {
        let apply = |grid: &mut [u16], idx: usize, delta: i32| {
            if delta > 0 {
                grid[idx] = grid[idx].saturating_add(1);
            } else {
                grid[idx] = grid[idx].saturating_sub(1);
            }
        };

        let geom = self.geom;
        let halos = &self.rule_halos[route.rule_idx];
        collect_route_halo_cells(
            geom,
            route,
            Some(&halos.table),
            true,
            halos.trace_width,
            (0.0, halos.r_tt, 0.0, halos.r_tv),
            (0.0, halos.r_vt, 0.0, halos.r_vv),
            halos.via_diameter,
            &mut self.stamped_t,
            &mut self.stamped_v,
            &mut self.stamped_slash,
            &mut self.stamped_bslash,
        );

        for &id in &self.stamped_t {
            apply(&mut self.occ_track, id as usize, delta);
        }
        for &id in &self.stamped_v {
            apply(&mut self.occ_via, id as usize, delta);
        }
        for &sq in &self.stamped_slash {
            apply(&mut self.occ_diag_slash, sq as usize, delta);
        }
        for &sq in &self.stamped_bslash {
            apply(&mut self.occ_diag_bslash, sq as usize, delta);
        }

        if self.antipad_grid.is_active() {
            for &(vx, vy, l_lo, l_hi) in &route.vias {
                self.antipad_grid.stamp_grid_via(
                    geom,
                    self.board,
                    vx,
                    vy,
                    l_lo,
                    l_hi,
                    route.net_id,
                    delta,
                );
            }
            for &(pos, diam, l_lo, l_hi) in &route.seeded_vias {
                self.antipad_grid.stamp_seeded_via(
                    geom,
                    self.board,
                    pos,
                    diam,
                    l_lo,
                    l_hi,
                    route.net_id,
                    delta,
                );
            }
        }
    }

    /// Temporarily adjust occupancy grids for all currently routed nets `A != skip_slot` from
    /// their default-anchored radii `r_anchor(A)` to exact pairwise radii `req(A, B)` for active
    /// net `B` (`active_rule_idx`):
    /// - Expanding channels add `+1` on outer annulus `[r_anchor(A), req(A, B))`.
    /// - Shrinking channels (narrow / tighter-clearance nets) subtract `-1` on exact deduplicated
    ///   `set_diff(anchor_cells(A), core_cells(A, B))`, skipping lattice loops in `O(1)` when the
    ///   discrete subtraction table is empty.
    ///
    /// Default-rule nets (`!needs_pairwise_delta`) return immediately in `O(1)`.
    /// Must be paired with [`Self::rollback_annular_net_deltas`] on every exit path.
    pub(crate) fn apply_annular_net_deltas(
        &mut self,
        routes: &[Option<NetRoute>],
        skip_slot: usize,
        active_rule_idx: usize,
    ) {
        debug_assert!(self.temp_net_occ_t.is_empty());
        debug_assert!(self.temp_net_occ_v.is_empty());
        debug_assert!(self.temp_net_occ_slash.is_empty());
        debug_assert!(self.temp_net_occ_bslash.is_empty());
        debug_assert!(self.temp_net_sub_t.is_empty());
        debug_assert!(self.temp_net_sub_v.is_empty());
        debug_assert!(self.temp_net_sub_slash.is_empty());
        debug_assert!(self.temp_net_sub_bslash.is_empty());

        if !self.needs_pairwise_delta(active_rule_idx) {
            return;
        }
        #[cfg(test)]
        {
            self.total_annular_delta_calls += 1;
        }

        let geom = self.geom;

        for (slot, maybe_route) in routes.iter().enumerate() {
            if slot == skip_slot {
                continue;
            }
            let Some(other) = maybe_route else {
                continue;
            };
            let ann = &self.pairwise_annuli[other.rule_idx][active_rule_idx];
            let other_halos = &self.rule_halos[other.rule_idx];
            let has_offgrid = !other.stub_segments.is_empty() || !other.seeded_vias.is_empty();

            // 1. Additive (+1) outer annulus for expanding channels.
            let run_add_lattice = !ann.add_table_is_empty;
            let run_add_cont = ann.has_add_continuous && has_offgrid;
            if run_add_lattice || run_add_cont {
                #[cfg(test)]
                {
                    self.total_annular_collect_calls += 1;
                    if run_add_lattice {
                        self.total_annular_lattice_scans += 1;
                    }
                }
                collect_route_halo_cells(
                    geom,
                    other,
                    run_add_lattice.then_some(&ann.add_table),
                    false,
                    other_halos.trace_width,
                    ann.add_stub_radii,
                    ann.add_via_radii,
                    other_halos.via_diameter,
                    &mut self.stamped_t,
                    &mut self.stamped_v,
                    &mut self.stamped_slash,
                    &mut self.stamped_bslash,
                );
                for &id in &self.stamped_t {
                    self.occ_track[id as usize] = self.occ_track[id as usize].saturating_add(1);
                    self.temp_net_occ_t.push(id);
                }
                for &id in &self.stamped_v {
                    self.occ_via[id as usize] = self.occ_via[id as usize].saturating_add(1);
                    self.temp_net_occ_v.push(id);
                }
                for &sq in &self.stamped_slash {
                    self.occ_diag_slash[sq as usize] =
                        self.occ_diag_slash[sq as usize].saturating_add(1);
                    self.temp_net_occ_slash.push(sq);
                }
                for &sq in &self.stamped_bslash {
                    self.occ_diag_bslash[sq as usize] =
                        self.occ_diag_bslash[sq as usize].saturating_add(1);
                    self.temp_net_occ_bslash.push(sq);
                }
            }

            // 2. Subtractive (-1) exact deduplicated `set_diff(anchor_cells(A), core_cells(A, B))`
            //    for shrinking channels (narrow and/or tighter-clearance active nets).
            let run_sub_lattice = !ann.sub_track_table_is_empty || !ann.sub_via_table_is_empty;
            let run_sub_cont = ann.has_sub_continuous && has_offgrid;
            if run_sub_lattice || run_sub_cont {
                #[cfg(test)]
                {
                    self.total_annular_collect_calls += 1;
                    if run_sub_lattice {
                        self.total_annular_lattice_scans += 1;
                    }
                }
                collect_route_halo_cells(
                    geom,
                    other,
                    run_sub_lattice.then_some(&ann.sub_table),
                    false,
                    other_halos.trace_width,
                    ann.sub_stub_radii,
                    ann.sub_via_radii,
                    other_halos.via_diameter,
                    &mut self.stamped_t,
                    &mut self.stamped_v,
                    &mut self.stamped_slash,
                    &mut self.stamped_bslash,
                );

                let has_sub_cand = [
                    &self.stamped_t,
                    &self.stamped_v,
                    &self.stamped_slash,
                    &self.stamped_bslash,
                ]
                .iter()
                .any(|v| !v.is_empty());
                if has_sub_cand {
                    #[cfg(test)]
                    {
                        self.total_sub_core_scans += 1;
                    }
                    collect_route_halo_cells(
                        geom,
                        other,
                        Some(&ann.core_table),
                        true,
                        other_halos.trace_width,
                        ann.core_stub_radii,
                        ann.core_via_radii,
                        other_halos.via_diameter,
                        &mut self.core_t,
                        &mut self.core_v,
                        &mut self.core_slash,
                        &mut self.core_bslash,
                    );
                    for_each_sorted_diff(&self.stamped_t, &self.core_t, |id| {
                        debug_assert!(self.occ_track[id as usize] > 0);
                        self.occ_track[id as usize] = self.occ_track[id as usize].saturating_sub(1);
                        self.temp_net_sub_t.push(id);
                    });
                    for_each_sorted_diff(&self.stamped_v, &self.core_v, |id| {
                        debug_assert!(self.occ_via[id as usize] > 0);
                        self.occ_via[id as usize] = self.occ_via[id as usize].saturating_sub(1);
                        self.temp_net_sub_v.push(id);
                    });
                    for_each_sorted_diff(&self.stamped_slash, &self.core_slash, |sq| {
                        debug_assert!(self.occ_diag_slash[sq as usize] > 0);
                        self.occ_diag_slash[sq as usize] =
                            self.occ_diag_slash[sq as usize].saturating_sub(1);
                        self.temp_net_sub_slash.push(sq);
                    });
                    for_each_sorted_diff(&self.stamped_bslash, &self.core_bslash, |sq| {
                        debug_assert!(self.occ_diag_bslash[sq as usize] > 0);
                        self.occ_diag_bslash[sq as usize] =
                            self.occ_diag_bslash[sq as usize].saturating_sub(1);
                        self.temp_net_sub_bslash.push(sq);
                    });
                }
            }
        }
    }

    /// Exact rollback of all temporary additive (`+1`) and subtractive (`-1`) deltas applied by
    /// [`Self::apply_annular_net_deltas`].
    pub(crate) fn rollback_annular_net_deltas(&mut self) {
        for id in self.temp_net_occ_t.drain(..) {
            self.occ_track[id as usize] = self.occ_track[id as usize].saturating_sub(1);
        }
        for id in self.temp_net_occ_v.drain(..) {
            self.occ_via[id as usize] = self.occ_via[id as usize].saturating_sub(1);
        }
        for sq in self.temp_net_occ_slash.drain(..) {
            self.occ_diag_slash[sq as usize] = self.occ_diag_slash[sq as usize].saturating_sub(1);
        }
        for sq in self.temp_net_occ_bslash.drain(..) {
            self.occ_diag_bslash[sq as usize] = self.occ_diag_bslash[sq as usize].saturating_sub(1);
        }
        for id in self.temp_net_sub_t.drain(..) {
            self.occ_track[id as usize] = self.occ_track[id as usize].saturating_add(1);
        }
        for id in self.temp_net_sub_v.drain(..) {
            self.occ_via[id as usize] = self.occ_via[id as usize].saturating_add(1);
        }
        for sq in self.temp_net_sub_slash.drain(..) {
            self.occ_diag_slash[sq as usize] = self.occ_diag_slash[sq as usize].saturating_add(1);
        }
        for sq in self.temp_net_sub_bslash.drain(..) {
            self.occ_diag_bslash[sq as usize] = self.occ_diag_bslash[sq as usize].saturating_add(1);
        }
    }

    #[inline]
    pub(crate) fn offset_xy(&self, x: u32, y: u32, dx: i32, dy: i32) -> Option<(u32, u32)> {
        self.geom.offset_xy(x, y, dx, dy)
    }

    /// Exact geometric clearance check for a necked stub (`stub.width < active_w`) against all
    /// foreign routes' tracks, stubs, and vias on `stub.layer`, avoiding false-positive PathFinder
    /// oscillation from `active_w`-inflated foreign halos.
    pub(crate) fn necked_stub_conflicts_with_routes(
        &self,
        net_id: NetId,
        stub: &StubSegment,
        routes: &[Option<NetRoute>],
        self_slot: usize,
    ) -> bool {
        let stub_half = stub.width.half_f64();
        for (slot, maybe_other) in routes.iter().enumerate() {
            if slot == self_slot {
                continue;
            }
            let Some(other) = maybe_other else {
                continue;
            };
            let eff_clr = self
                .board
                .effective_clearance(Some(net_id), Some(other.net_id))
                .0 as f64;
            let other_half = self.rule_halos[other.rule_idx].trace_width.half_f64();
            let other_via_half = self.rule_halos[other.rule_idx].via_diameter.half_f64();
            let req_track = stub_half + other_half + eff_clr;
            for path in &other.paths {
                for w in path.windows(2) {
                    if w[0].l == stub.layer && w[1].l == stub.layer {
                        let seg = Segment::new(
                            self.cell_point(w[0].x, w[0].y),
                            self.cell_point(w[1].x, w[1].y),
                        );
                        if segment_to_segment_distance_nm(stub.seg, seg) < req_track {
                            return true;
                        }
                    }
                }
            }
            for ostub in &other.stub_segments {
                if ostub.layer == stub.layer {
                    let req = stub_half + ostub.width.half_f64() + eff_clr;
                    if segment_to_segment_distance_nm(stub.seg, ostub.seg) < req {
                        return true;
                    }
                }
            }
            let min_hole_clr = self.board.rules.effective_min_hole_clearance().0.max(0) as f64;
            let other_via_drill_half = self.rule_halos[other.rule_idx].via_drill.half_f64();
            let req_via = (stub_half + other_via_half + eff_clr)
                .max(stub_half + other_via_drill_half + min_hole_clr);
            for &(vx, vy, l_lo, l_hi) in &other.vias {
                if stub.layer >= l_lo && stub.layer <= l_hi {
                    let vpos = self.cell_point(vx, vy);
                    if point_to_segment_distance_nm(vpos, stub.seg) < req_via {
                        return true;
                    }
                }
            }
            for &(vpos, diam, l_lo, l_hi) in &other.seeded_vias {
                if stub.layer >= l_lo && stub.layer <= l_hi {
                    let req = stub_half + diam.half_f64() + eff_clr.max(min_hole_clr);
                    if point_to_segment_distance_nm(vpos, stub.seg) < req {
                        return true;
                    }
                }
            }
        }
        false
    }

    pub(crate) fn has_conflict(
        &self,
        route: &NetRoute,
        routes: &[Option<NetRoute>],
        self_slot: usize,
    ) -> bool {
        for &idx in &route.track_cells {
            if self.occ_track[idx] > 1 {
                return true;
            }
        }
        for &idx in &route.stub_check_cells {
            if self.occ_track[idx] > 1 {
                return true;
            }
        }
        for check in &route.necked_stub_checks {
            if check.cells.iter().any(|&idx| self.occ_track[idx] > 1)
                && self.necked_stub_conflicts_with_routes(
                    route.net_id,
                    &route.stub_segments[check.stub_idx],
                    routes,
                    self_slot,
                )
            {
                return true;
            }
        }
        for &sq in &route.diag_slash_cells {
            if self.occ_diag_slash[sq] > 1 {
                return true;
            }
        }
        for &sq in &route.diag_bslash_cells {
            if self.occ_diag_bslash[sq] > 1 {
                return true;
            }
        }
        for &(vx, vy, l_lo, l_hi) in &route.vias {
            for l in l_lo..=l_hi {
                if self.occ_via[self.idx(vx, vy, l)] > 1 {
                    return true;
                }
            }
        }
        for &(pos, _, l_lo, l_hi) in &route.seeded_vias {
            let (vx, vy) = self.snap_point(pos);
            for l in l_lo..=l_hi {
                if self.occ_via[self.idx(vx, vy, l)] > 1 {
                    return true;
                }
            }
        }
        false
    }
}

/// Expand a routed net's lattice features (when `table` is `Some`) and off-grid pad stubs /
/// ripupable seeded vias (through `stub_radii = (in_tt, out_tt, in_tv, out_tv)` and
/// `via_radii = (in_vt, out_vt, in_vv, out_vv)`) into sorted, deduplicated `stamped_*` cell lists.
#[expect(clippy::too_many_arguments)]
fn collect_route_halo_cells(
    geom: GridGeom,
    route: &NetRoute,
    table: Option<&HaloTable>,
    include_self_diag: bool,
    route_active_w: Nm,
    stub_radii: (f64, f64, f64, f64),
    via_radii: (f64, f64, f64, f64),
    base_via_d: Nm,
    stamped_t: &mut Vec<u32>,
    stamped_v: &mut Vec<u32>,
    stamped_slash: &mut Vec<u32>,
    stamped_bslash: &mut Vec<u32>,
) {
    stamped_t.clear();
    stamped_v.clear();
    stamped_slash.clear();
    stamped_bslash.clear();

    if let Some(table) = table {
        for &idx in &route.track_cells {
            let c = geom.cell_of(idx);
            for &(dx, dy) in &table.tt {
                if let Some((nx, ny)) = geom.offset_xy(c.x, c.y, dx, dy) {
                    stamped_t.push(geom.idx(nx, ny, c.l) as u32);
                }
            }
            for &(dx, dy) in &table.tv {
                if let Some((nx, ny)) = geom.offset_xy(c.x, c.y, dx, dy) {
                    stamped_v.push(geom.idx(nx, ny, c.l) as u32);
                }
            }
            for &(dx, dy) in &table.track_to_slash {
                if let Some((sx, sy)) = geom.offset_diag_xy(c.x, c.y, dx, dy) {
                    stamped_slash.push(geom.idx(sx, sy, c.l) as u32);
                }
            }
            for &(dx, dy) in &table.track_to_bslash {
                if let Some((sx, sy)) = geom.offset_diag_xy(c.x, c.y, dx, dy) {
                    stamped_bslash.push(geom.idx(sx, sy, c.l) as u32);
                }
            }
        }

        for &sq in &route.diag_slash_cells {
            if include_self_diag {
                stamped_slash.push(sq as u32);
                stamped_bslash.push(sq as u32);
            }
            let c = geom.cell_of(sq);
            for &(dx, dy) in &table.slash_to_track {
                if let Some((nx, ny)) = geom.offset_xy(c.x, c.y, dx, dy) {
                    stamped_t.push(geom.idx(nx, ny, c.l) as u32);
                }
            }
            for &(dx, dy) in &table.slash_to_via {
                if let Some((nx, ny)) = geom.offset_xy(c.x, c.y, dx, dy) {
                    stamped_v.push(geom.idx(nx, ny, c.l) as u32);
                }
            }
        }

        for &sq in &route.diag_bslash_cells {
            if include_self_diag {
                stamped_slash.push(sq as u32);
                stamped_bslash.push(sq as u32);
            }
            let c = geom.cell_of(sq);
            for &(dx, dy) in &table.bslash_to_track {
                if let Some((nx, ny)) = geom.offset_xy(c.x, c.y, dx, dy) {
                    stamped_t.push(geom.idx(nx, ny, c.l) as u32);
                }
            }
            for &(dx, dy) in &table.bslash_to_via {
                if let Some((nx, ny)) = geom.offset_xy(c.x, c.y, dx, dy) {
                    stamped_v.push(geom.idx(nx, ny, c.l) as u32);
                }
            }
        }

        for &(vx, vy, l_lo, l_hi) in &route.vias {
            for l in l_lo..=l_hi {
                for &(dx, dy) in &table.vt {
                    if let Some((nx, ny)) = geom.offset_xy(vx, vy, dx, dy) {
                        stamped_t.push(geom.idx(nx, ny, l) as u32);
                    }
                }
                for &(dx, dy) in &table.vv {
                    if let Some((nx, ny)) = geom.offset_xy(vx, vy, dx, dy) {
                        stamped_v.push(geom.idx(nx, ny, l) as u32);
                    }
                }
                for &(dx, dy) in &table.via_to_slash {
                    if let Some((sx, sy)) = geom.offset_diag_xy(vx, vy, dx, dy) {
                        stamped_slash.push(geom.idx(sx, sy, l) as u32);
                    }
                }
                for &(dx, dy) in &table.via_to_bslash {
                    if let Some((sx, sy)) = geom.offset_diag_xy(vx, vy, dx, dy) {
                        stamped_bslash.push(geom.idx(sx, sy, l) as u32);
                    }
                }
            }
        }
    }

    // Stamp exact continuous clearance halos around emitted off-grid Tier-2/Tier-3 pad stubs
    // and ripupable seeded tracks using each segment's actual width (shrinking for necked stubs
    // and expanding for ripupable seeded tracks wider than `route_active_w`).
    let (in_tt, out_tt, in_tv, out_tv) = stub_radii;
    let has_stub_tt = out_tt > in_tt;
    let has_stub_tv = out_tv > in_tv;
    if has_stub_tt || has_stub_tv {
        for stub in &route.stub_segments {
            let delta = stub.width.half_f64() - route_active_w.half_f64();
            let eff_in_tt = if has_stub_tt && in_tt > 0.0 {
                (in_tt + delta).max(0.0)
            } else {
                0.0
            };
            let eff_out_tt = if has_stub_tt {
                (out_tt + delta).max(0.0)
            } else {
                0.0
            };
            let eff_in_tv = if has_stub_tv && in_tv > 0.0 {
                (in_tv + delta).max(0.0)
            } else {
                0.0
            };
            let eff_out_tv = if has_stub_tv {
                (out_tv + delta).max(0.0)
            } else {
                0.0
            };
            let max_stub_r = eff_out_tt.max(eff_out_tv);
            let seg = stub.seg;
            let l = stub.layer;
            let (x0, x1, y0, y1) = geom.bbox_cell_range(seg.bbox(), max_stub_r);
            for y in y0..=y1 {
                for x in x0..=x1 {
                    let pt = geom.cell_point(x, y);
                    let d = point_to_segment_distance_nm(pt, seg);
                    if has_stub_tt && d >= eff_in_tt && d < eff_out_tt {
                        stamped_t.push(geom.idx(x, y, l) as u32);
                    }
                    if has_stub_tv && d >= eff_in_tv && d < eff_out_tv {
                        stamped_v.push(geom.idx(x, y, l) as u32);
                    }
                    if has_stub_tt && x + 1 < geom.nx && y + 1 < geom.ny {
                        let p11 = geom.cell_point(x + 1, y + 1);
                        let p10 = geom.cell_point(x + 1, y);
                        let p01 = geom.cell_point(x, y + 1);
                        let ds = segment_to_segment_distance_nm(Segment::new(pt, p11), seg);
                        if ds >= eff_in_tt && ds < eff_out_tt {
                            stamped_slash.push(geom.idx(x, y, l) as u32);
                        }
                        let db = segment_to_segment_distance_nm(Segment::new(p10, p01), seg);
                        if db >= eff_in_tt && db < eff_out_tt {
                            stamped_bslash.push(geom.idx(x, y, l) as u32);
                        }
                    }
                }
            }
        }
    }

    // Stamp continuous clearance halos around off-grid ripupable seeded vias.
    let (in_vt, out_vt, in_vv, out_vv) = via_radii;
    let has_via_vt = out_vt > in_vt;
    let has_via_vv = out_vv > in_vv;
    if has_via_vt || has_via_vv {
        for &(pos, diam, l_lo, l_hi) in &route.seeded_vias {
            let extra_r = (diam.half_f64() - base_via_d.half_f64()).max(0.0);
            let eff_in_vt = if has_via_vt && in_vt > 0.0 {
                in_vt + extra_r
            } else {
                0.0
            };
            let eff_out_vt = if has_via_vt { out_vt + extra_r } else { 0.0 };
            let eff_in_vv = if has_via_vv && in_vv > 0.0 {
                in_vv + extra_r
            } else {
                0.0
            };
            let eff_out_vv = if has_via_vv { out_vv + extra_r } else { 0.0 };
            let max_r = eff_out_vt.max(eff_out_vv);
            let (x0, x1, y0, y1) = geom.bbox_cell_range(Rect::new(pos, pos), max_r);
            for y in y0.saturating_sub(1)..=y1 {
                for x in x0.saturating_sub(1)..=x1 {
                    let pt = geom.cell_point(x, y);
                    let d = pt.distance_nm(pos);
                    let bt = has_via_vt && d >= eff_in_vt && d < eff_out_vt;
                    let bv = has_via_vv && d >= eff_in_vv && d < eff_out_vv;
                    let (bs, bb) = if has_via_vt && x + 1 < geom.nx && y + 1 < geom.ny {
                        let p11 = geom.cell_point(x + 1, y + 1);
                        let p10 = geom.cell_point(x + 1, y);
                        let p01 = geom.cell_point(x, y + 1);
                        let ds = point_to_segment_distance_nm(pos, Segment::new(pt, p11));
                        let db = point_to_segment_distance_nm(pos, Segment::new(p10, p01));
                        (
                            ds >= eff_in_vt && ds < eff_out_vt,
                            db >= eff_in_vt && db < eff_out_vt,
                        )
                    } else {
                        (false, false)
                    };
                    if bt || bv || bs || bb {
                        for l in l_lo..=l_hi {
                            let id = geom.idx(x, y, l) as u32;
                            if bt {
                                stamped_t.push(id);
                            }
                            if bv {
                                stamped_v.push(id);
                            }
                            if bs {
                                stamped_slash.push(id);
                            }
                            if bb {
                                stamped_bslash.push(id);
                            }
                        }
                    }
                }
            }
        }
    }

    stamped_t.sort_unstable();
    stamped_t.dedup();
    stamped_v.sort_unstable();
    stamped_v.dedup();
    stamped_slash.sort_unstable();
    stamped_slash.dedup();
    stamped_bslash.sort_unstable();
    stamped_bslash.dedup();
}

/// Precompute all integer grid offsets `(dx, dy)` whose Euclidean distance in nm is
/// strictly less than `required_nm`.
pub(crate) fn build_disk_halo(required_nm: f64, pitch_nm: f64) -> Vec<(i32, i32)> {
    build_disk_annulus(0.0, required_nm, pitch_nm)
}

/// Precompute integer grid offsets `(dx, dy)` lying strictly in the outer annulus
/// `[inner_nm, outer_nm)` such that `build_disk_halo(inner) ⊔ build_disk_annulus(inner, outer)
/// == build_disk_halo(outer)`.
pub(crate) fn build_disk_annulus(inner_nm: f64, outer_nm: f64, pitch_nm: f64) -> Vec<(i32, i32)> {
    if outer_nm <= inner_nm {
        return Vec::new();
    }
    let r = outer_nm.div_euclid(pitch_nm) as i32;
    let inner_sq = inner_nm * inner_nm;
    let outer_sq = outer_nm * outer_nm;
    let mut offsets = Vec::new();
    for dy in -r..=r {
        for dx in -r..=r {
            let dist_sq = ((dx as f64) * pitch_nm).powi(2) + ((dy as f64) * pitch_nm).powi(2);
            let above_inner = inner_nm <= 0.0 || dist_sq + 1.0 >= inner_sq;
            if above_inner && dist_sq + 1.0 < outer_sq {
                offsets.push((dx, dy));
            }
        }
    }
    offsets
}

/// Precompute integer offsets `(dx, dy)` from a diagonal unit square `(sx, sy)` to a grid point
/// `(sx + dx, sy + dy)` whose exact Euclidean distance to the unit diagonal segment lies in
/// `[inner_nm, outer_nm)`.
pub(crate) fn build_diag_to_point_annulus(
    inner_nm: f64,
    outer_nm: f64,
    pitch_nm: f64,
    is_slash: bool,
) -> Vec<(i32, i32)> {
    if outer_nm <= inner_nm {
        return Vec::new();
    }
    let r = outer_nm.div_euclid(pitch_nm) as i32;
    let inner_sq = inner_nm * inner_nm;
    let outer_sq = outer_nm * outer_nm;
    let pitch_sq = pitch_nm * pitch_nm;
    let mut offsets = Vec::new();
    for dy in -r..=(r + 1) {
        for dx in -r..=(r + 1) {
            let u = dx as f64;
            let v = dy as f64;
            let dist_sq_units = if is_slash {
                let t = (0.5 * (u + v)).clamp(0.0, 1.0);
                (u - t) * (u - t) + (v - t) * (v - t)
            } else {
                let t = (0.5 * (1.0 - u + v)).clamp(0.0, 1.0);
                let cx = 1.0 - t;
                let cy = t;
                (u - cx) * (u - cx) + (v - cy) * (v - cy)
            };
            let dist_sq = dist_sq_units * pitch_sq;
            let above_inner = inner_nm <= 0.0 || dist_sq + 1.0 >= inner_sq;
            if above_inner && dist_sq + 1.0 < outer_sq {
                offsets.push((dx, dy));
            }
        }
    }
    offsets
}

/// Negate offsets to invert a `diag-square -> point` halo into the exact symmetric
/// `point -> diag-square` halo.
pub(crate) fn invert_halo(halo: &[(i32, i32)]) -> Vec<(i32, i32)> {
    halo.iter().map(|&(dx, dy)| (-dx, -dy)).collect()
}

pub(crate) fn net_bbox_perimeter(board: &Board, pad_indices: &[usize]) -> i64 {
    let mut min_x = i64::MAX;
    let mut max_x = i64::MIN;
    let mut min_y = i64::MAX;
    let mut max_y = i64::MIN;
    for &pad_idx in pad_indices {
        let pad = &board.pads[pad_idx];
        min_x = min_x.min(pad.position.x.0);
        max_x = max_x.max(pad.position.x.0);
        min_y = min_y.min(pad.position.y.0);
        max_y = max_y.max(pad.position.y.0);
    }
    if min_x > max_x {
        0
    } else {
        (max_x - min_x) + (max_y - min_y)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::GridRouter;
    use pcb_core::{LayerId, Router};

    #[test]
    fn memory_scales_independently_of_net_count_on_fixed_grid() {
        let cfg = GridConfig::default(); // 0.25 mm pitch
        // 99 * 0.25 mm = 24.75 mm -> nx = 100, ny = 100, nl = 2 => 20,000 cells.
        let build_fixed_grid_board = |net_count: usize| -> Board {
            let mut b = Board::builder(
                format!("scale_{net_count}"),
                Rect::from_mm(0.0, 0.0, 24.75, 24.75),
            )
            .layers(2);
            for i in 0..net_count {
                let net = b.add_net(format!("N{i}"));
                let col = (i % 20) as f64;
                let row = (i / 20) as f64;
                let x = 1.0 + col * 1.1;
                let y = 1.0 + row * 2.0;
                b.add_smd_circle_pad(
                    format!("P{i}_A"),
                    Point::mm(x, y),
                    Nm::from_mm(0.4),
                    LayerId(0),
                    Some(net),
                );
                b.add_smd_circle_pad(
                    format!("P{i}_B"),
                    Point::mm(x + 0.5, y + 0.5),
                    Nm::from_mm(0.4),
                    LayerId(1),
                    Some(net),
                );
            }
            let board = b.build();
            board
                .validate()
                .expect("synthetic scaling board must validate");
            board
        };

        let board_2 = build_fixed_grid_board(2);
        let board_200 = build_fixed_grid_board(200);
        let engine_2 = GridEngine::new(&board_2, &cfg).expect("engine 2");
        let engine_200 = GridEngine::new(&board_200, &cfg).expect("engine 200");

        assert_eq!(engine_2.geom.nx, 100);
        assert_eq!(engine_2.geom.ny, 100);
        assert_eq!(engine_2.geom.nl, 2);
        assert_eq!(engine_200.geom.nx, 100);
        assert_eq!(engine_200.geom.ny, 100);
        assert_eq!(engine_200.geom.nl, 2);

        let engine_delta = engine_200.heap_bytes() - engine_2.heap_bytes();
        let pad_grid_delta =
            engine_200.pad_obstacles.heap_bytes() - engine_2.pad_obstacles.heap_bytes();
        assert!(
            engine_delta <= 64 * 1024,
            "expected GridEngine 200-vs-2 net delta <= 64 KiB, got {engine_delta} B"
        );
        assert!(
            pad_grid_delta <= 64 * 1024,
            "expected PadObstacleGrid 200-vs-2 net delta <= 64 KiB, got {pad_grid_delta} B"
        );
    }

    #[test]
    fn memory_combined_unit_scale_stays_under_budget() {
        // Synthetic 270x108 mm, 4-layer, 312-net board at default 0.25 mm pitch (~1.87M cells).
        let mut b =
            Board::builder("combined_unit_synth", Rect::from_mm(0.0, 0.0, 270.0, 108.0)).layers(4);
        for i in 0..312usize {
            let net = b.add_net(format!("N{i}"));
            let col = (i % 26) as f64;
            let row = (i / 26) as f64;
            let x = 5.0 + col * 10.0;
            let y = 5.0 + row * 8.0;
            b.add_smd_circle_pad(
                format!("P{i}_A"),
                Point::mm(x, y),
                Nm::from_mm(0.8),
                LayerId(0),
                Some(net),
            );
            b.add_smd_circle_pad(
                format!("P{i}_B"),
                Point::mm(x + 3.0, y + 2.0),
                Nm::from_mm(0.8),
                LayerId(3),
                Some(net),
            );
        }
        let board = b.build();
        board
            .validate()
            .expect("synthetic combined_unit board must validate");

        let cfg = GridConfig::default();
        let engine = GridEngine::new(&board, &cfg).expect("engine init");
        assert_eq!(engine.geom.nx, 1081);
        assert_eq!(engine.geom.ny, 433);
        assert_eq!(engine.geom.nl, 4);

        let pad_bytes = engine.pad_obstacles.heap_bytes();
        let total_bytes = engine.heap_bytes();
        assert!(
            pad_bytes <= 64 * 1024 * 1024,
            "PadObstacleGrid heap_bytes ({pad_bytes} B) exceeded 64 MiB cap"
        );
        assert!(
            total_bytes <= 512 * 1024 * 1024,
            "GridEngine heap_bytes ({total_bytes} B) exceeded 512 MiB cap"
        );
    }

    #[test]
    fn grid_geom_helpers_halo_perimeter_and_router_name() {
        assert_eq!(GridRouter::default().name(), "grid-pathfinder");

        let geom = GridGeom {
            origin_x: 1_000_000,
            origin_y: 2_000_000,
            pitch: 500_000,
            nx: 20,
            ny: 10,
            nl: 2,
        };
        // snap_point rounds to nearest grid cell and clamps to [0, nx-1] x [0, ny-1]
        assert_eq!(geom.snap_point(Point::nm(2_200_000, 3_600_000)), (2, 3));
        assert_eq!(geom.snap_point(Point::nm(0, 0)), (0, 0));
        assert_eq!(geom.snap_point(Point::nm(50_000_000, 50_000_000)), (19, 9));

        // offset_xy checks all 4 boundary conditions
        assert_eq!(geom.offset_xy(5, 4, 2, -1), Some((7, 3)));
        assert_eq!(geom.offset_xy(0, 4, -1, 0), None);
        assert_eq!(geom.offset_xy(5, 0, 0, -1), None);
        assert_eq!(geom.offset_xy(19, 4, 1, 0), None);
        assert_eq!(geom.offset_xy(5, 9, 0, 1), None);

        // bbox_cell_range maps a non-origin Rect + reach into clamped half-open cell ranges
        let rect = Rect::new(
            Point::nm(3_000_000, 3_500_000),
            Point::nm(5_000_000, 4_500_000),
        );
        let (x0, x1, y0, y1) = geom.bbox_cell_range(rect, 500_000.0);
        assert_eq!((x0, x1, y0, y1), (2, 11, 1, 8));

        // build_disk_halo returns symmetric Euclidean disk offsets with strict `< required_nm`
        let halo_exact = build_disk_halo(1_000_000.0, 500_000.0);
        assert!(halo_exact.contains(&(0, 0)));
        assert!(halo_exact.contains(&(1, 1)));
        assert!(!halo_exact.contains(&(2, 0)));
        let halo = build_disk_halo(1_050_000.0, 500_000.0);
        assert!(halo.contains(&(2, 0)));
        assert!(halo.contains(&(-2, 0)));
        assert!(halo.contains(&(0, 2)));
        assert!(!halo.contains(&(2, 1)));

        // net_bbox_perimeter computes half-perimeter (dx + dy) of pad positions
        let mut b = Board::builder("perim", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let n1 = b.add_net("N1");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(2.0, 3.0),
            Nm::from_mm(0.8),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_circle_pad(
            "P2",
            Point::mm(10.0, 8.0),
            Nm::from_mm(0.8),
            LayerId::TOP,
            Some(n1),
        );
        let board = b.build();
        assert_eq!(net_bbox_perimeter(&board, &[0, 1]), 13_000_000);
        assert_eq!(net_bbox_perimeter(&board, &[]), 0);
    }

    #[test]
    fn diag_halo_symmetry_and_x_crossing_conflict_detection() {
        // Pitch = 0.50 mm, trace_width = 0.15 mm, clearance = 0.15 mm -> req_tt = 0.30 mm < 0.353 mm (pitch / sqrt(2)).
        // Endpoints do NOT conflict across the square, so only same-square X-crossing catches it!
        let mut b = Board::builder("diag_x", Rect::from_mm(0.0, 0.0, 10.0, 10.0)).layers(1);
        b = b.rules(pcb_core::DesignRules {
            trace_width: Nm::from_mm(0.15),
            clearance: Nm::from_mm(0.15),
            ..Default::default()
        });
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");
        let board = b.build();
        let cfg = GridConfig {
            pitch: Nm::from_mm(0.5),
            ..Default::default()
        };
        let mut engine = GridEngine::new(&board, &cfg).expect("engine");

        let sq = engine.idx(6, 6, 0);
        let r_slash = NetRoute {
            net_id: n1,
            rule_idx: engine.rule_index_for_net(n1),
            paths: vec![],
            track_cells: vec![engine.idx(6, 6, 0), engine.idx(7, 7, 0)],
            diag_slash_cells: vec![sq],
            diag_bslash_cells: vec![],
            vias: vec![],
            stub_segments: vec![],
            stub_check_cells: vec![],
            necked_stub_checks: vec![],
            seeded_vias: vec![],
            seeded_geometry: None,
        };
        let r_bslash = NetRoute {
            net_id: n2,
            rule_idx: engine.rule_index_for_net(n2),
            paths: vec![],
            track_cells: vec![engine.idx(7, 6, 0), engine.idx(6, 7, 0)],
            diag_slash_cells: vec![],
            diag_bslash_cells: vec![sq],
            vias: vec![],
            stub_segments: vec![],
            stub_check_cells: vec![],
            necked_stub_checks: vec![],
            seeded_vias: vec![],
            seeded_geometry: None,
        };

        engine.stamp_net(&r_slash, 1);
        assert!(!engine.has_conflict(&r_slash, &[], 0));
        assert_eq!(engine.occ_diag_slash[sq], 1);
        assert_eq!(engine.occ_diag_bslash[sq], 1);

        engine.stamp_net(&r_bslash, 1);
        assert!(
            engine.has_conflict(&r_slash, &[], 0),
            "slash route must detect X-crossing"
        );
        assert!(
            engine.has_conflict(&r_bslash, &[], 1),
            "bslash route must detect X-crossing"
        );

        engine.stamp_net(&r_bslash, -1);
        engine.stamp_net(&r_slash, -1);
        assert_eq!(engine.occ_diag_slash[sq], 0);
        assert_eq!(engine.occ_diag_bslash[sq], 0);

        // Also check stub_check_cells conflict boundary (occ == 1 -> false, occ == 2 -> true)
        // and diag_bslash_cells boundary (occ == 1 -> false, occ == 2 -> true).
        let stub_c = engine.idx(2, 2, 0);
        let r_stub = NetRoute {
            net_id: n1,
            rule_idx: 0,
            paths: vec![],
            track_cells: vec![],
            diag_slash_cells: vec![],
            diag_bslash_cells: vec![],
            vias: vec![],
            stub_segments: vec![],
            stub_check_cells: vec![stub_c],
            necked_stub_checks: vec![],
            seeded_vias: vec![],
            seeded_geometry: None,
        };
        engine.occ_track[stub_c] = 1;
        assert!(!engine.has_conflict(&r_stub, &[], 0));
        engine.occ_track[stub_c] = 2;
        assert!(engine.has_conflict(&r_stub, &[], 0));
        engine.occ_track[stub_c] = 0;

        engine.occ_diag_bslash[sq] = 1;
        assert!(!engine.has_conflict(&r_bslash, &[], 1));
        engine.occ_diag_bslash[sq] = 2;
        assert!(engine.has_conflict(&r_bslash, &[], 1));
        engine.occ_diag_bslash[sq] = 0;
    }

    #[test]
    fn halo_table_is_empty_offset_diag_xy_and_invert_halo() {
        let empty = HaloTable {
            tt: vec![],
            tv: vec![],
            vt: vec![],
            vv: vec![],
            slash_to_track: vec![],
            track_to_slash: vec![],
            bslash_to_track: vec![],
            track_to_bslash: vec![],
            slash_to_via: vec![],
            via_to_slash: vec![],
            bslash_to_via: vec![],
            via_to_bslash: vec![],
        };
        assert!(empty.is_empty());

        let mut cases: Vec<HaloTable> = (0..10)
            .map(|_| HaloTable {
                tt: vec![],
                tv: vec![],
                vt: vec![],
                vv: vec![],
                slash_to_track: vec![],
                track_to_slash: vec![],
                bslash_to_track: vec![],
                track_to_bslash: vec![],
                slash_to_via: vec![],
                via_to_slash: vec![],
                bslash_to_via: vec![],
                via_to_bslash: vec![],
            })
            .collect();
        cases[0].tt.push((0, 0));
        cases[1].tv.push((0, 0));
        cases[2].vt.push((0, 0));
        cases[3].vv.push((0, 0));
        cases[4].slash_to_track.push((0, 0));
        cases[5].bslash_to_track.push((0, 0));
        cases[6].slash_to_via.push((0, 0));
        cases[7].bslash_to_via.push((0, 0));
        cases[8].via_to_slash.push((0, 0));
        cases[9].via_to_bslash.push((0, 0));
        for (i, t) in cases.iter().enumerate() {
            assert!(
                !t.is_empty(),
                "HaloTable field {i} must make is_empty false"
            );
        }

        // GridGeom::offset_diag_xy exact bounds on 4 x 5 grid (valid diag corners: x in 0..=2, y in 0..=3)
        let geom = GridGeom {
            nx: 4,
            ny: 5,
            nl: 1,
            origin_x: 0,
            origin_y: 0,
            pitch: 100_000,
        };
        assert_eq!(geom.offset_diag_xy(1, 1, 1, 1), Some((2, 2)));
        assert_eq!(geom.offset_diag_xy(2, 2, -1, -1), Some((1, 1)));
        assert_eq!(geom.offset_diag_xy(0, 0, 0, 0), Some((0, 0)));
        assert_eq!(geom.offset_diag_xy(2, 3, 0, 0), Some((2, 3)));
        assert_eq!(geom.offset_diag_xy(0, 1, -1, 0), None);
        assert_eq!(geom.offset_diag_xy(1, 0, 0, -1), None);
        assert_eq!(geom.offset_diag_xy(2, 1, 1, 0), None);
        assert_eq!(geom.offset_diag_xy(1, 3, 0, 1), None);

        // invert_halo exact negation
        assert_eq!(invert_halo(&[(2, -3), (-1, 4)]), vec![(-2, 3), (1, -4)]);
    }

    #[test]
    fn annulus_builders_match_exact_euclidean_geometry() {
        let pitch = 10.0f64;
        assert!(build_disk_annulus(20.0, 10.0, pitch).is_empty());
        assert!(build_disk_annulus(10.0, 10.0, pitch).is_empty());
        assert_eq!(build_disk_annulus(0.0, 10.0, pitch), vec![(0, 0)]);
        assert_eq!(
            build_disk_annulus(0.0, 100.5f64.sqrt(), pitch),
            vec![(0, 0)]
        );
        let mut ring = build_disk_annulus(100.5f64.sqrt(), 15.0, pitch);
        ring.sort_unstable();
        let mut expected_ring = vec![
            (-1, -1),
            (-1, 0),
            (-1, 1),
            (0, -1),
            (0, 1),
            (1, -1),
            (1, 0),
            (1, 1),
        ];
        expected_ring.sort_unstable();
        assert_eq!(ring, expected_ring);

        // Brute-force oracle for build_diag_to_point_annulus on both `/` and `\`
        assert!(build_diag_to_point_annulus(20.0, 10.0, pitch, true).is_empty());
        assert!(build_diag_to_point_annulus(10.0, 10.0, pitch, false).is_empty());
        for is_slash in [true, false] {
            let seg = if is_slash {
                Segment::new(Point::nm(0, 0), Point::nm(10, 10))
            } else {
                Segment::new(Point::nm(10, 0), Point::nm(0, 10))
            };
            for (inner, outer) in [(0.0, 15.0), (100.5f64.sqrt(), 22.0), (0.0, 100.5f64.sqrt())] {
                let mut got = build_diag_to_point_annulus(inner, outer, pitch, is_slash);
                got.sort_unstable();
                let mut expected: Vec<(i32, i32)> = Vec::new();
                for dy in -5i32..=6i32 {
                    for dx in -5i32..=6i32 {
                        let d = point_to_segment_distance_nm(
                            Point::nm(dx as i64 * 10, dy as i64 * 10),
                            seg,
                        );
                        let dist_sq = d * d;
                        let above_inner = inner <= 0.0 || dist_sq + 1.0 >= inner * inner;
                        if above_inner && dist_sq + 1.0 < outer * outer {
                            expected.push((dx, dy));
                        }
                    }
                }
                expected.sort_unstable();
                assert_eq!(
                    got, expected,
                    "diag annulus mismatch for is_slash={is_slash} [{inner}, {outer})"
                );
            }
        }
    }

    #[test]
    fn rule_halos_annular_deltas_static_checks_and_stub_halo_stamping() {
        use pcb_core::{DesignRules, KeepoutRestrictions, LayerId, LayerSet, Polygon};

        // 1. Multi-rule board with cutout + tracks keepout
        let mut b = Board::builder("grid_unit", Rect::from_mm(0.0, 0.0, 12.0, 12.0))
            .layers(2)
            .rules(DesignRules {
                trace_width: Nm::from_mm(0.2),
                clearance: Nm::from_mm(0.2),
                via_diameter: Nm::from_mm(0.6),
                via_drill: Nm::from_mm(0.3),
                edge_clearance: Nm::from_mm(0.5),
                ..Default::default()
            });
        let n_base = b.add_net("BASE");
        let n_wide = b.add_net_with_rules("WIDE", Some(Nm::from_mm(0.6)), None);
        let n_clr = b.add_net_with_rules("CLR", None, Some(Nm::from_mm(0.6)));
        // Cutout [5.0..6.0, 5.0..6.0]
        b.add_cutout(Polygon::from_rect(Rect::from_mm(5.0, 5.0, 6.0, 6.0)));
        // Tracks-only keepout [8.0..9.0, 2.0..3.0] on layer 0
        b.add_keepout_with_restrictions(
            "KO_T",
            Rect::from_mm(8.0, 2.0, 9.0, 3.0),
            LayerSet::Single(LayerId(0)),
            KeepoutRestrictions {
                tracks: true,
                vias: false,
                copper_pours: false,
            },
        );
        let board = b.build();
        let cfg = GridConfig {
            pitch: Nm::from_mm(0.5),
            ..Default::default()
        };
        let mut engine = GridEngine::new(&board, &cfg).expect("engine");

        // rule_index_for_net & needs_pairwise_delta
        let idx_base = engine.rule_index_for_net(n_base);
        let idx_wide = engine.rule_index_for_net(n_wide);
        let idx_clr = engine.rule_index_for_net(n_clr);
        assert_ne!(idx_wide, idx_base);
        assert_ne!(idx_clr, idx_base);
        assert_ne!(idx_wide, idx_clr);
        assert!(!engine.needs_pairwise_delta(idx_base));
        assert!(engine.needs_pairwise_delta(idx_wide));
        assert!(engine.needs_pairwise_delta(idx_clr));

        // apply_annular_net_deltas & rollback_annular_net_deltas
        let r_base = NetRoute {
            net_id: n_base,
            rule_idx: idx_base,
            paths: vec![],
            track_cells: vec![engine.idx(4, 4, 0)],
            diag_slash_cells: vec![],
            diag_bslash_cells: vec![],
            vias: vec![],
            stub_segments: vec![],
            stub_check_cells: vec![],
            necked_stub_checks: vec![],
            seeded_vias: vec![],
            seeded_geometry: None,
        };
        let routes = vec![Some(r_base), None];
        engine.apply_annular_net_deltas(&routes, 1, idx_base);
        assert!(engine.temp_net_occ_t.is_empty());
        engine.apply_annular_net_deltas(&routes, 1, idx_clr);
        assert!(!engine.temp_net_occ_t.is_empty());
        let outer_cell = engine.idx(5, 4, 0);
        assert!(engine.occ_track[outer_cell] >= 1);
        engine.rollback_annular_net_deltas();
        assert_eq!(engine.occ_track[outer_cell], 0);

        // is_static_diag_blocked
        let free_sq = engine.idx(2, 2, 0);
        let saved = engine.static_flags[free_sq];
        engine.static_flags[free_sq] = 0;
        assert!(!engine.is_static_diag_blocked(free_sq, true));
        assert!(!engine.is_static_diag_blocked(free_sq, false));
        engine.static_flags[free_sq] = STATIC_DIAG_SLASH_BLOCKED;
        assert!(engine.is_static_diag_blocked(free_sq, true));
        assert!(!engine.is_static_diag_blocked(free_sq, false));
        engine.static_flags[free_sq] = STATIC_DIAG_BSLASH_BLOCKED;
        assert!(!engine.is_static_diag_blocked(free_sq, true));
        assert!(engine.is_static_diag_blocked(free_sq, false));
        engine.static_flags[free_sq] = saved;

        // is_track_cell_statically_blocked:
        // Cell (15, 5) = (7.5mm, 2.5mm) is 0.5mm from KO_T (x=8.0):
        // base_w=0.2 (half=0.1) -> false; wide_w=1.2mm (half=0.6) -> true; exact w=1.0mm (half=0.5) -> false
        let c_ko = engine.idx(15, 5, 0);
        assert!(!engine.is_track_cell_statically_blocked(15, 5, 0, c_ko, Nm::from_mm(0.2)));
        assert!(engine.is_track_cell_statically_blocked(15, 5, 0, c_ko, Nm::from_mm(1.2)));
        assert!(!engine.is_track_cell_statically_blocked(15, 5, 0, c_ko, Nm::from_mm(1.0)));
        // Cell (9, 11) = (4.5mm, 5.5mm) is 0.5mm from cutout (x=5.0); edge_clearance=0.5mm ->
        // base edge_t = 0.6mm (blocked), neckdown w=0.0 -> edge_t=0.5mm -> margin == edge_t -> NOT blocked!
        let c_cut = engine.idx(9, 11, 0);
        assert!(engine.is_track_cell_statically_blocked(9, 11, 0, c_cut, Nm::from_mm(0.2)));
        assert!(!engine.is_track_cell_statically_blocked(9, 11, 0, c_cut, Nm::ZERO));

        // is_diag_statically_blocked: both `/` and `\`, base vs wide vs neckdown, cutout + keepout
        // Square (15, 5) spans [7.5..8.0, 2.5..3.0], right edge x=8.0 touches KO_T [8..9, 2..3]:
        // `/` goes (7.5,2.5)->(8.0,3.0) (d=0 -> blocked), `\` goes (8.0,2.5)->(7.5,3.0) (d=0 -> blocked).
        // Square (14, 5) spans [7.0..7.5, 2.5..3.0] -> 0.5mm from KO_T:
        // base (half=0.1) -> false, wide (w=1.2, half=0.6) -> true, exact (w=1.0, half=0.5) -> false!
        let sq_ko = engine.idx(14, 5, 0);
        for is_slash in [true, false] {
            assert!(!engine.is_diag_statically_blocked(
                14,
                5,
                0,
                sq_ko,
                is_slash,
                Nm::from_mm(0.2)
            ));
            assert!(engine.is_diag_statically_blocked(14, 5, 0, sq_ko, is_slash, Nm::from_mm(1.2)));
            assert!(!engine.is_diag_statically_blocked(
                14,
                5,
                0,
                sq_ko,
                is_slash,
                Nm::from_mm(1.0)
            ));
        }
        // Square (8, 11) spans [4.0..4.5, 5.5..6.0] -> 0.5mm from cutout (x=5.0), edge_clearance=0.5:
        // base (edge_t=0.6) -> blocked; neck (w=0.0, edge_t=0.5) -> NOT blocked!
        let sq_cut = engine.idx(8, 11, 0);
        for is_slash in [true, false] {
            assert!(engine.is_diag_statically_blocked(
                8,
                11,
                0,
                sq_cut,
                is_slash,
                Nm::from_mm(0.2)
            ));
            assert!(!engine.is_diag_statically_blocked(8, 11, 0, sq_cut, is_slash, Nm::ZERO));
        }

        // is_segment_board_margin_at_least on cutout board:
        // start fails, end fails, exact boundary passes, midpoint grazes cutout corner fails
        assert!(!engine.is_segment_board_margin_at_least(
            Segment::new(Point::mm(4.6, 5.5), Point::mm(3.0, 5.5)),
            500_000.0
        ));
        assert!(!engine.is_segment_board_margin_at_least(
            Segment::new(Point::mm(3.0, 5.5), Point::mm(4.6, 5.5)),
            500_000.0
        ));
        assert!(engine.is_segment_board_margin_at_least(
            Segment::new(Point::mm(4.5, 5.5), Point::mm(4.5, 4.5)),
            500_000.0
        ));
        // Diagonal whose endpoints are > 0.6mm from cutout [5..6, 5..6] but midpoint passes 0.35mm from (5,5)
        assert!(!engine.is_segment_board_margin_at_least(
            Segment::new(Point::mm(4.0, 5.5), Point::mm(5.5, 4.0)),
            600_000.0
        ));
        assert!(engine.is_segment_board_margin_at_least(
            Segment::new(Point::mm(4.0, 5.5), Point::mm(5.5, 4.0)),
            200_000.0
        ));

        // Rect-only board branch of is_segment_board_margin_at_least and is_track_cell_statically_blocked
        let rect_board = Board::builder("rect_seg", Rect::from_mm(0.0, 0.0, 10.0, 10.0))
            .layers(1)
            .build();
        let rect_eng = GridEngine::new(&rect_board, &cfg).expect("rect_eng");
        assert!(rect_eng.is_segment_board_margin_at_least(
            Segment::new(Point::mm(2.0, 2.0), Point::mm(8.0, 2.0)),
            1_000_000.0
        ));
        assert!(!rect_eng.is_segment_board_margin_at_least(
            Segment::new(Point::mm(0.2, 2.0), Point::mm(8.0, 2.0)),
            1_000_000.0
        ));

        // collect_route_halo_cells stub_segments stamping (zero radius, full disk, and outer annulus)
        let empty_table = HaloTable {
            tt: vec![],
            tv: vec![],
            vt: vec![],
            vv: vec![],
            slash_to_track: vec![],
            track_to_slash: vec![],
            bslash_to_track: vec![],
            track_to_bslash: vec![],
            slash_to_via: vec![],
            via_to_slash: vec![],
            bslash_to_via: vec![],
            via_to_bslash: vec![],
        };
        let stub_seg = Segment::new(engine.cell_point(4, 4), engine.cell_point(6, 4));
        let stub_route = NetRoute {
            net_id: n_base,
            rule_idx: 0,
            paths: vec![],
            track_cells: vec![],
            diag_slash_cells: vec![],
            diag_bslash_cells: vec![],
            vias: vec![],
            stub_segments: vec![StubSegment {
                seg: stub_seg,
                layer: 0,
                width: board.rules.trace_width,
            }],
            stub_check_cells: vec![],
            necked_stub_checks: vec![],
            seeded_vias: vec![],
            seeded_geometry: None,
        };
        let (mut st, mut sv, mut ss, mut sb) = (vec![], vec![], vec![], vec![]);
        collect_route_halo_cells(
            engine.geom,
            &stub_route,
            Some(&empty_table),
            false,
            board.rules.trace_width,
            (0.0, 0.0, 0.0, 0.0),
            (0.0, 0.0, 0.0, 0.0),
            board.rules.via_diameter,
            &mut st,
            &mut sv,
            &mut ss,
            &mut sb,
        );
        assert!(st.is_empty() && sv.is_empty() && ss.is_empty() && sb.is_empty());

        let pitch_f = engine.geom.pitch as f64;
        // Full disk: in = 0.0, out_tt = 1.2 * pitch, out_tv = 1.7 * pitch
        collect_route_halo_cells(
            engine.geom,
            &stub_route,
            Some(&empty_table),
            false,
            board.rules.trace_width,
            (0.0, 1.2 * pitch_f, 0.0, 1.7 * pitch_f),
            (0.0, 0.0, 0.0, 0.0),
            board.rules.via_diameter,
            &mut st,
            &mut sv,
            &mut ss,
            &mut sb,
        );
        assert!(st.contains(&(engine.idx(5, 4, 0) as u32)));
        assert!(st.contains(&(engine.idx(5, 5, 0) as u32)));
        assert!(!st.contains(&(engine.idx(5, 6, 0) as u32)));
        assert!(sv.contains(&(engine.idx(5, 5, 0) as u32)));
        assert!(ss.contains(&(engine.idx(4, 4, 0) as u32)));
        assert!(sb.contains(&(engine.idx(4, 4, 0) as u32)));

        // Proper annulus: in_tt = 0.8 * pitch, out_tt = 1.6 * pitch; in_tv = 1.2 * pitch, out_tv = 2.2 * pitch
        collect_route_halo_cells(
            engine.geom,
            &stub_route,
            Some(&empty_table),
            false,
            board.rules.trace_width,
            (0.8 * pitch_f, 1.6 * pitch_f, 1.2 * pitch_f, 2.2 * pitch_f),
            (0.0, 0.0, 0.0, 0.0),
            board.rules.via_diameter,
            &mut st,
            &mut sv,
            &mut ss,
            &mut sb,
        );
        // On-segment cell (5, 4) has d = 0 < in_tt -> excluded from annulus!
        assert!(!st.contains(&(engine.idx(5, 4, 0) as u32)));
        // Cell (5, 5) has d = 1.0 * pitch in [0.8, 1.6) -> included in st, excluded from sv (d < 1.2)!
        assert!(st.contains(&(engine.idx(5, 5, 0) as u32)));
        assert!(!sv.contains(&(engine.idx(5, 5, 0) as u32)));
        // Cell (5, 6) has d = 2.0 * pitch in [1.2, 2.2) -> included in sv, excluded from st!
        assert!(sv.contains(&(engine.idx(5, 6, 0) as u32)));
        assert!(!st.contains(&(engine.idx(5, 6, 0) as u32)));
        // Diagonal squares at y=5 (distance 1.0*pitch to stub at y=4) lie in [0.8, 1.6)
        assert!(ss.contains(&(engine.idx(4, 5, 0) as u32)));
        assert!(sb.contains(&(engine.idx(4, 5, 0) as u32)));
        // Diagonal squares directly touching stub (y=4, d=0) excluded from annulus
        assert!(!ss.contains(&(engine.idx(4, 4, 0) as u32)));
        assert!(!sb.contains(&(engine.idx(4, 4, 0) as u32)));
    }

    #[test]
    fn grid_engine_rejects_u32_wrapping_board_dimensions() {
        let cfg = GridConfig::default();
        let pitch = cfg.pitch.0;
        let wrap_span = (1_i64 << 32) * pitch;
        let router = GridRouter::new(cfg);

        // (width / pitch) + 1 == 2^32 + 1, which silently wraps to 1 if cast to u32 before checking.
        let wide_board = Board::builder(
            "u32_wrap_x",
            Rect::new(Point::nm(0, 0), Point::nm(wrap_span, 10 * pitch)),
        )
        .layers(2)
        .build();
        assert!(wide_board.validate().is_ok());
        let err_x = router.route(&wide_board).unwrap_err();
        assert!(
            matches!(err_x, RouteError::Unsupported(_)),
            "expected RouteError::Unsupported for u32-wrapping nx, got {err_x:?}"
        );

        // Same wrap along the y-axis: (height / pitch) + 1 == 2^32 + 1.
        let tall_board = Board::builder(
            "u32_wrap_y",
            Rect::new(Point::nm(0, 0), Point::nm(10 * pitch, wrap_span)),
        )
        .layers(2)
        .build();
        assert!(tall_board.validate().is_ok());
        let err_y = router.route(&tall_board).unwrap_err();
        assert!(
            matches!(err_y, RouteError::Unsupported(_)),
            "expected RouteError::Unsupported for u32-wrapping ny, got {err_y:?}"
        );
    }

    #[test]
    fn grid_geom_try_new_enforces_bounds_and_checked_arithmetic() {
        // Non-zero origin at the exact MAX_GRID_CELLS (10_000 x 1_000 x 2 = 20_000_000) boundary.
        let exact_rect = Rect::new(
            Point::nm(100, 200),
            Point::nm(100 + 9_999 * 10, 200 + 999 * 10),
        );
        let geom =
            GridGeom::try_new(exact_rect, 2, Nm(10)).expect("exact MAX_GRID_CELLS should fit");
        assert_eq!(geom.nx, 10_000);
        assert_eq!(geom.ny, 1_000);
        assert_eq!(geom.nl, 2);
        assert_eq!(geom.origin_x, 100);
        assert_eq!(geom.origin_y, 200);
        assert_eq!(geom.pitch, 10);
        assert_eq!(geom.total_cells(), 20_000_000);

        // One extra column pushes total above MAX_GRID_CELLS.
        let over_rect = Rect::new(
            Point::nm(100, 200),
            Point::nm(100 + 10_000 * 10, 200 + 999 * 10),
        );
        assert!(matches!(
            GridGeom::try_new(over_rect, 2, Nm(10)),
            Err(RouteError::Unsupported(_))
        ));

        // Zero layers -> total == 0 -> Unsupported.
        let unit_rect = Rect::new(Point::nm(0, 0), Point::nm(10, 10));
        assert!(matches!(
            GridGeom::try_new(unit_rect, 0, Nm(10)),
            Err(RouteError::Unsupported(_))
        ));

        // 256 layers exceeds u8::MAX even though total_cells (256 * 2 * 2) <= MAX_GRID_CELLS.
        assert!(matches!(
            GridGeom::try_new(unit_rect, 256, Nm(10)),
            Err(RouteError::Unsupported(_))
        ));

        // u128 multiplication overflow (nx ~ 2^63, ny ~ 2^63, nl = 4 -> > u128::MAX).
        let huge_rect = Rect::new(Point::nm(0, 0), Point::nm(i64::MAX, i64::MAX));
        assert!(matches!(
            GridGeom::try_new(huge_rect, 4, Nm(1)),
            Err(RouteError::Unsupported(_))
        ));

        // Non-positive pitch -> InvalidBoard.
        assert!(matches!(
            GridGeom::try_new(unit_rect, 2, Nm::ZERO),
            Err(RouteError::InvalidBoard(_))
        ));
        assert!(matches!(
            GridGeom::try_new(unit_rect, 2, Nm(-10)),
            Err(RouteError::InvalidBoard(_))
        ));

        // Inverted outline (negative width or height) -> InvalidBoard.
        let neg_w = Rect {
            min: Point::nm(20, 0),
            max: Point::nm(10, 10),
        };
        let neg_h = Rect {
            min: Point::nm(0, 20),
            max: Point::nm(10, 10),
        };
        assert!(matches!(
            GridGeom::try_new(neg_w, 2, Nm(10)),
            Err(RouteError::InvalidBoard(_))
        ));
        assert!(matches!(
            GridGeom::try_new(neg_h, 2, Nm(10)),
            Err(RouteError::InvalidBoard(_))
        ));
    }

    #[test]
    fn new_seeded_power_diag_cost_and_ripup_partitioning() {
        use pcb_core::{Layer, LayerId, LayerRole, RouteSeed, Track, Via};

        let mut b = Board::builder("new_seeded_test", Rect::from_mm(0.0, 0.0, 10.0, 10.0))
            .custom_layers(vec![
                Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
                Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
                Layer::with_role(LayerId(2), "B.Cu", LayerRole::Signal),
            ]);
        let n_skip = b.add_net("SKIP");
        let n_one_pad = b.add_net("ONE_PAD");
        let n_routable = b.add_net("ROUTABLE");

        for (name, net, x) in [
            ("SK1", n_skip, 2.0),
            ("SK2", n_skip, 4.0),
            ("OP1", n_one_pad, 6.0),
            ("R1", n_routable, 2.0),
            ("R2", n_routable, 8.0),
        ] {
            let y = if net == n_routable { 8.0 } else { 2.0 };
            b.add_smd_circle_pad(
                name,
                Point::mm(x, y),
                Nm::from_mm(0.5),
                LayerId(0),
                Some(net),
            );
        }
        let board = b.build();

        let mk_track = |net, y| Track {
            net,
            layer: LayerId(0),
            start: Point::mm(2.0, y),
            end: Point::mm(4.0, y),
            width: Nm::from_um(250),
        };
        let mk_via = |net, x| Via {
            net,
            position: Point::mm(x, 5.0),
            diameter: Nm::from_um(600),
            drill: Nm::from_um(300),
            start_layer: LayerId(0),
            end_layer: LayerId(2),
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        };
        let seed = RouteSeed {
            allow_power_layer_tracks: true,
            allow_ripup: true,
            skip_nets: vec![n_skip],
            existing_tracks: vec![
                mk_track(n_skip, 2.0),
                mk_track(n_one_pad, 3.0),
                mk_track(n_routable, 8.0),
            ],
            existing_vias: vec![
                mk_via(n_skip, 2.0),
                mk_via(n_one_pad, 4.0),
                mk_via(n_routable, 6.0),
            ],
            ..Default::default()
        };

        let cfg = GridConfig {
            ortho_cost: 100,
            diag_cost: 141,
            ..Default::default()
        };
        let engine = GridEngine::new_seeded(&board, &cfg, &seed).unwrap();
        let expected_diag = ((u64::from(POWER_LAYER_TRACK_COST_ORTHO) * 141) / 100) as u32;
        assert_eq!(engine.layer_power_penalty_diag[1], expected_diag);
        assert_eq!(engine.fixed_copper.tracks.len(), 2);
        assert_eq!(engine.ripup_tracks.len(), 1);
        assert_eq!(engine.ripup_tracks[0].net, n_routable);
        assert_eq!(engine.fixed_copper.vias.len(), 2);
        assert_eq!(engine.ripup_vias.len(), 1);
        assert_eq!(engine.ripup_vias[0].net, n_routable);

        // ortho_cost == 0 fallback must not divide by zero and must equal POWER_LAYER_TRACK_COST_ORTHO.
        let cfg_zero = GridConfig {
            ortho_cost: 0,
            diag_cost: 141,
            ..Default::default()
        };
        let engine_zero = GridEngine::new_seeded(&board, &cfg_zero, &seed).unwrap();
        assert_eq!(
            engine_zero.layer_power_penalty_diag[1],
            POWER_LAYER_TRACK_COST_ORTHO
        );

        // apply_annular_net_deltas with a seeded_via on `other` and a wider/higher-clearance active netclass.
        let mut b2 =
            Board::builder("annular_seeded", Rect::from_mm(0.0, 0.0, 10.0, 10.0)).layers(2);
        let n_base = b2.add_net("BASE");
        let n_wide = b2.add_net_with_rules("WIDE", Some(Nm::from_um(500)), Some(Nm::from_um(400)));
        let board2 = b2.build();
        let mut eng2 = GridEngine::new_seeded(&board2, &cfg, &RouteSeed::default()).unwrap();
        let wide_rule_idx = eng2.rule_index_for_net(n_wide);
        let base_rule_idx = eng2.rule_index_for_net(n_base);
        let other = NetRoute {
            net_id: n_base,
            rule_idx: base_rule_idx,
            paths: Vec::new(),
            track_cells: Vec::new(),
            diag_slash_cells: Vec::new(),
            diag_bslash_cells: Vec::new(),
            vias: Vec::new(),
            stub_segments: Vec::new(),
            stub_check_cells: Vec::new(),
            necked_stub_checks: Vec::new(),
            seeded_vias: vec![(Point::mm(5.0, 5.0), Nm::from_um(600), 0, 1)],
            seeded_geometry: None,
        };
        eng2.apply_annular_net_deltas(&[Some(other.clone())], 99, wide_rule_idx);
        // base r_vt = 300 + 125 + 200 = 625um; req_vt = 300 + 250 + 400 = 950um.
        // Cell at (5.75, 5.0) is 750um in [625, 950) -> occ_track == 1.
        // Cell at (6.00, 5.0) is 1000um >= 950 -> occ_track == 0.
        let (xt_in, yt_in) = eng2.snap_point(Point::mm(5.75, 5.0));
        let (xt_out, yt_out) = eng2.snap_point(Point::mm(6.0, 5.0));
        assert_eq!(eng2.occ_track[eng2.idx(xt_in, yt_in, 0)], 1);
        assert_eq!(eng2.occ_track[eng2.idx(xt_out, yt_out, 0)], 0);
        // base r_vv = 600 + 200 = 800um; req_vv = 600 + 400 = 1000um.
        // Cell at (5.75, 5.5) is sqrt(0.75^2 + 0.5^2) = 901.4um in [800, 1000) -> occ_via == 1.
        // Cell at (6.00, 5.0) is 1000um >= 1000 -> occ_via == 0.
        let (xv_in, yv_in) = eng2.snap_point(Point::mm(5.75, 5.5));
        assert_eq!(eng2.occ_via[eng2.idx(xv_in, yv_in, 0)], 1);
        assert_eq!(eng2.occ_via[eng2.idx(xt_out, yt_out, 0)], 0);
        eng2.rollback_annular_net_deltas();

        // has_conflict on seeded_vias for occ_via = 0, 1, 2.
        let (vx, vy) = eng2.snap_point(Point::mm(5.0, 5.0));
        let via_id = eng2.idx(vx, vy, 0);
        eng2.occ_via[via_id] = 0;
        assert!(!eng2.has_conflict(&other, &[], 0));
        eng2.occ_via[via_id] = 1;
        assert!(!eng2.has_conflict(&other, &[], 0));
        eng2.occ_via[via_id] = 2;
        assert!(eng2.has_conflict(&other, &[], 0));
    }

    #[test]
    fn collect_route_halo_cells_seeded_via_exact_disk_annulus_and_bounds() {
        let geom =
            GridGeom::try_new(Rect::from_mm(0.0, 0.0, 2.5, 2.5), 2, Nm::from_um(250)).unwrap();
        let empty_table = HaloTable {
            tt: Vec::new(),
            tv: Vec::new(),
            vt: Vec::new(),
            vv: Vec::new(),
            track_to_slash: Vec::new(),
            track_to_bslash: Vec::new(),
            slash_to_track: Vec::new(),
            bslash_to_track: Vec::new(),
            slash_to_via: Vec::new(),
            bslash_to_via: Vec::new(),
            via_to_slash: Vec::new(),
            via_to_bslash: Vec::new(),
        };
        let base_via_d = Nm::from_um(600);
        let mk_route = |pos: Point, diam: Nm| NetRoute {
            net_id: pcb_core::NetId(1),
            rule_idx: 0,
            paths: Vec::new(),
            track_cells: Vec::new(),
            diag_slash_cells: Vec::new(),
            diag_bslash_cells: Vec::new(),
            vias: Vec::new(),
            stub_segments: Vec::new(),
            stub_check_cells: Vec::new(),
            necked_stub_checks: Vec::new(),
            seeded_vias: vec![(pos, diam, 0, 1)],
            seeded_geometry: None,
        };

        let mut st = Vec::new();
        let mut sv = Vec::new();
        let mut ss = Vec::new();
        let mut sb = Vec::new();

        // 1. Zero via_radii must stamp nothing even when diam > base_via_d.
        let r_big = mk_route(Point::mm(1.25, 1.25), Nm::from_um(800));
        collect_route_halo_cells(
            geom,
            &r_big,
            Some(&empty_table),
            false,
            Nm::from_um(250),
            (0.0, 0.0, 0.0, 0.0),
            (0.0, 0.0, 0.0, 0.0),
            base_via_d,
            &mut st,
            &mut sv,
            &mut ss,
            &mut sb,
        );
        assert!(st.is_empty() && sv.is_empty() && ss.is_empty() && sb.is_empty());

        // Helper: brute-force exact expected sets over the entire 11x11 grid.
        let check_exact = |pos: Point, diam: Nm, via_radii: (f64, f64, f64, f64)| {
            let route = mk_route(pos, diam);
            let (mut at, mut av, mut as_, mut ab) =
                (Vec::new(), Vec::new(), Vec::new(), Vec::new());
            collect_route_halo_cells(
                geom,
                &route,
                Some(&empty_table),
                false,
                Nm::from_um(250),
                (0.0, 0.0, 0.0, 0.0),
                via_radii,
                base_via_d,
                &mut at,
                &mut av,
                &mut as_,
                &mut ab,
            );
            let (in_vt, out_vt, in_vv, out_vv) = via_radii;
            let extra_r = (diam.half_f64() - base_via_d.half_f64()).max(0.0);
            let eff_in_vt = if in_vt > 0.0 { in_vt + extra_r } else { 0.0 };
            let eff_out_vt = out_vt + extra_r;
            let eff_in_vv = if in_vv > 0.0 { in_vv + extra_r } else { 0.0 };
            let eff_out_vv = out_vv + extra_r;

            let (mut et, mut ev, mut es, mut eb) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
            for y in 0..geom.ny {
                for x in 0..geom.nx {
                    let pt = geom.cell_point(x, y);
                    let d = pt.distance_nm(pos);
                    let bt = d >= eff_in_vt && d < eff_out_vt;
                    let bv = d >= eff_in_vv && d < eff_out_vv;
                    let (bs, bb) = if x + 1 < geom.nx && y + 1 < geom.ny {
                        let p11 = geom.cell_point(x + 1, y + 1);
                        let p10 = geom.cell_point(x + 1, y);
                        let p01 = geom.cell_point(x, y + 1);
                        let ds = point_to_segment_distance_nm(pos, Segment::new(pt, p11));
                        let db = point_to_segment_distance_nm(pos, Segment::new(p10, p01));
                        (
                            ds >= eff_in_vt && ds < eff_out_vt,
                            db >= eff_in_vt && db < eff_out_vt,
                        )
                    } else {
                        (false, false)
                    };
                    for l in 0..=1u8 {
                        let id = geom.idx(x, y, l) as u32;
                        if bt {
                            et.push(id);
                        }
                        if bv {
                            ev.push(id);
                        }
                        if bs {
                            es.push(id);
                        }
                        if bb {
                            eb.push(id);
                        }
                    }
                }
            }
            et.sort_unstable();
            ev.sort_unstable();
            es.sort_unstable();
            eb.sort_unstable();
            assert_eq!(at, et, "stamped_t mismatch");
            assert_eq!(av, ev, "stamped_v mismatch");
            assert_eq!(as_, es, "stamped_slash mismatch");
            assert_eq!(ab, eb, "stamped_bslash mismatch");
        };

        // 2. Full disk with exact grid-multiple radii (hits exact d == eff_out_vt, ds == eff_out_vt,
        //    db == eff_out_vt, d == eff_out_vv) and oversized via (extra_r = 100um).
        check_exact(
            Point::mm(1.25, 1.25),
            Nm::from_um(800),
            (0.0, 400_000.0, 0.0, 650_000.0),
        );
        // 3. Annulus (in_vt > 0, in_vv > 0) with exact boundary hits (eff_in_vt = 500um, eff_out_vt = 750um,
        //    eff_in_vv = 750um, eff_out_vv = 1000um) and oversized via (extra_r = 100um).
        check_exact(
            Point::mm(1.25, 1.25),
            Nm::from_um(800),
            (400_000.0, 650_000.0, 650_000.0, 900_000.0),
        );
        // 4. Top-right corner via: exercises x + 1 < geom.nx and y + 1 < geom.ny boundary clamping.
        check_exact(
            Point::mm(2.5, 2.5),
            Nm::from_um(600),
            (0.0, 300_000.0, 0.0, 300_000.0),
        );
        // 5. Tiny radius < pitch: exercises bbox_cell_range(max_r + pitch_f) so square (x-1, y-1)
        //    whose p11 corner hits `pos` is still visited for slash/bslash.
        check_exact(
            Point::mm(1.25, 1.25),
            Nm::from_um(600),
            (0.0, 100_000.0, 0.0, 100_000.0),
        );
    }

    #[test]
    fn lazy_exact_conflict_confirmation_prevents_false_positives_on_necked_stubs() {
        use pcb_core::DesignRules;

        // Board with base signal width 0.2 mm, clearance 0.2 mm, and wide power net 0.8 mm.
        // Wide net B has a necked 0.25 mm stub at y = 5.0 mm (x = 4.0..5.0 mm).
        // Foreign signal net A (0.2 mm) runs parallel at y = 5.5 mm (distance = 0.50 mm):
        //   - Full-width B (0.8 mm) vs A (0.2 mm) requires 0.4 + 0.1 + 0.2 = 0.70 mm -> A's
        //     annular halo inflates onto B's stub check cells (occ_track > 1).
        //   - Necked stub (0.25 mm) vs A (0.2 mm) requires 0.125 + 0.1 + 0.2 = 0.425 mm ->
        //     0.50 mm >= 0.425 mm, so lazy exact confirmation MUST report NO conflict!
        // Moving A to y = 5.25 mm (distance = 0.25 mm < 0.425 mm) MUST report a real conflict.
        let mut b = Board::builder("necked_conflict", Rect::from_mm(0.0, 0.0, 10.0, 10.0))
            .layers(2)
            .rules(DesignRules {
                trace_width: Nm::from_mm(0.2),
                clearance: Nm::from_mm(0.2),
                ..Default::default()
            });
        let n_sig = b.add_net("SIG");
        let n_pwr = b.add_net_with_rules("PWR", Some(Nm::from_mm(0.8)), None);
        let board = b.build();
        let cfg = GridConfig {
            pitch: Nm::from_mm(0.25),
            ..Default::default()
        };
        let mut eng = GridEngine::new(&board, &cfg).expect("engine");

        let sig_rule = eng.rule_index_for_net(n_sig);
        let pwr_rule = eng.rule_index_for_net(n_pwr);

        let stub_seg = Segment::new(Point::mm(4.0, 5.0), Point::mm(5.0, 5.0));
        let check_cell = eng.idx(18, 20, 0); // (4.5 mm, 5.0 mm)
        let r_pwr = NetRoute {
            net_id: n_pwr,
            rule_idx: pwr_rule,
            paths: Vec::new(),
            track_cells: Vec::new(),
            diag_slash_cells: Vec::new(),
            diag_bslash_cells: Vec::new(),
            vias: Vec::new(),
            stub_segments: vec![StubSegment {
                seg: stub_seg,
                layer: 0,
                width: Nm::from_mm(0.25),
            }],
            stub_check_cells: Vec::new(),
            necked_stub_checks: vec![NeckedStubCheck {
                stub_idx: 0,
                cells: vec![check_cell],
            }],
            seeded_vias: Vec::new(),
            seeded_geometry: None,
        };

        // 1. Foreign track at y = 5.5 mm (grid row 22): 0.50 mm away -> false-positive in occ_track,
        //    but lazy exact check confirms clearance (0.50 >= 0.425) -> has_conflict == false.
        let r_sig_clear = NetRoute {
            net_id: n_sig,
            rule_idx: sig_rule,
            paths: vec![vec![
                Cell { x: 16, y: 22, l: 0 },
                Cell { x: 20, y: 22, l: 0 },
            ]],
            track_cells: (16..=20).map(|x| eng.idx(x, 22, 0)).collect(),
            diag_slash_cells: Vec::new(),
            diag_bslash_cells: Vec::new(),
            vias: Vec::new(),
            stub_segments: Vec::new(),
            stub_check_cells: Vec::new(),
            necked_stub_checks: Vec::new(),
            seeded_vias: Vec::new(),
            seeded_geometry: None,
        };

        let routes_clear = vec![Some(r_sig_clear.clone()), Some(r_pwr.clone())];
        eng.stamp_net(&r_sig_clear, 1);
        eng.stamp_net(&r_pwr, 1);
        eng.apply_annular_net_deltas(&routes_clear, 1, pwr_rule);
        assert!(
            eng.occ_track[check_cell] > 1,
            "foreign 0.8mm-inflated annular halo must overlap necked stub check cell"
        );
        assert!(
            !eng.has_conflict(&r_pwr, &routes_clear, 1),
            "lazy exact confirmation must suppress false-positive conflict on necked stub"
        );
        eng.rollback_annular_net_deltas();
        eng.stamp_net(&r_pwr, -1);
        eng.stamp_net(&r_sig_clear, -1);

        // 2. Foreign track at y = 5.25 mm (grid row 21): 0.25 mm away < 0.425 mm -> real conflict!
        let r_sig_close = NetRoute {
            net_id: n_sig,
            rule_idx: sig_rule,
            paths: vec![vec![
                Cell { x: 16, y: 21, l: 0 },
                Cell { x: 20, y: 21, l: 0 },
            ]],
            track_cells: (16..=20).map(|x| eng.idx(x, 21, 0)).collect(),
            diag_slash_cells: Vec::new(),
            diag_bslash_cells: Vec::new(),
            vias: Vec::new(),
            stub_segments: Vec::new(),
            stub_check_cells: Vec::new(),
            necked_stub_checks: Vec::new(),
            seeded_vias: Vec::new(),
            seeded_geometry: None,
        };

        let routes_close = vec![Some(r_sig_close.clone()), Some(r_pwr.clone())];
        eng.stamp_net(&r_sig_close, 1);
        eng.stamp_net(&r_pwr, 1);
        eng.apply_annular_net_deltas(&routes_close, 1, pwr_rule);
        assert!(eng.occ_track[check_cell] > 1);
        assert!(
            eng.has_conflict(&r_pwr, &routes_close, 1),
            "lazy exact confirmation must report genuine clearance violation on necked stub"
        );
        eng.rollback_annular_net_deltas();
        eng.stamp_net(&r_pwr, -1);
        eng.stamp_net(&r_sig_close, -1);

        // 3. When occ_track[check_cell] == 1 (no foreign overlap), has_conflict must return false
        //    even if a close foreign route is in `routes` (kills `> 1 -> >= 1` in has_conflict).
        eng.occ_track[check_cell] = 1;
        assert!(!eng.has_conflict(&r_pwr, &routes_close, 1));
        eng.occ_track[check_cell] = 0;

        // 4. Exhaustive boundary checks on `necked_stub_conflicts_with_routes` for paths (via step +
        //    exact boundary), foreign stubs (layer + exact/inside), vias (span bounds + exact/inside),
        //    and seeded_vias (span bounds + exact/inside).
        let mut b4 = Board::builder("necked_boundaries", Rect::from_mm(0.0, 0.0, 10.0, 10.0))
            .layers(4)
            .rules(DesignRules {
                trace_width: Nm::from_mm(0.2),
                clearance: Nm::from_mm(0.2),
                via_diameter: Nm::from_mm(0.6),
                via_drill: Nm::from_mm(0.3),
                ..Default::default()
            });
        let na = b4.add_net("A");
        let nb = b4.add_net_with_rules("B", Some(Nm::from_mm(0.8)), None);
        let board4 = b4.build();
        let eng4 = GridEngine::new(&board4, &cfg).expect("eng4");
        let rule_a = eng4.rule_index_for_net(na);
        let stub_l1 = StubSegment {
            seg: Segment::new(Point::mm(4.0, 5.0), Point::mm(5.0, 5.0)),
            layer: 1,
            width: Nm::from_mm(0.2), // half = 0.1 mm
        };
        let empty_other = || NetRoute {
            net_id: na,
            rule_idx: rule_a,
            paths: Vec::new(),
            track_cells: Vec::new(),
            diag_slash_cells: Vec::new(),
            diag_bslash_cells: Vec::new(),
            vias: Vec::new(),
            stub_segments: Vec::new(),
            stub_check_cells: Vec::new(),
            necked_stub_checks: Vec::new(),
            seeded_vias: Vec::new(),
            seeded_geometry: None,
        };

        // 4a. Foreign path: cross-layer via step (l=0 -> l=1) right on top of stub is NOT a track
        //     on layer 1 (kills `&& -> ||` on w[0].l == stub.layer && w[1].l == stub.layer).
        let mut other_via_step = empty_other();
        other_via_step.paths.push(vec![
            Cell { x: 18, y: 20, l: 0 },
            Cell { x: 18, y: 20, l: 1 },
        ]);
        assert!(!eng4.necked_stub_conflicts_with_routes(
            nb,
            &stub_l1,
            &[Some(other_via_step), None],
            1
        ));

        // 4b. Foreign path exact boundary: req_track = 0.1 + 0.1 + 0.2 = 0.4 mm.
        //     Use pitch=0.2mm so grid row at +0.4mm hits exact equality (d == req_track -> false).
        let cfg_02 = GridConfig {
            pitch: Nm::from_mm(0.2),
            ..Default::default()
        };
        let eng4_02 = GridEngine::new(&board4, &cfg_02).expect("eng4_02");
        let mut other_exact_path = empty_other();
        // stub_l1 at y=5.0mm (row 25); row 27 is y=5.4mm (exact d = 0.4mm == req_track).
        other_exact_path.paths.push(vec![
            Cell { x: 20, y: 27, l: 1 },
            Cell { x: 25, y: 27, l: 1 },
        ]);
        assert!(!eng4_02.necked_stub_conflicts_with_routes(
            nb,
            &stub_l1,
            &[Some(other_exact_path), None],
            1
        ));

        // 4c. Foreign stub: wrong layer -> false; exact boundary (d = 0.1 + 0.15 + 0.2 = 0.45mm) -> false;
        //     inside (d = 0.449mm) -> true.
        let mut other_stub_wrong_l = empty_other();
        other_stub_wrong_l.stub_segments.push(StubSegment {
            seg: Segment::new(Point::mm(4.0, 5.0), Point::mm(5.0, 5.0)),
            layer: 0,
            width: Nm::from_mm(0.3),
        });
        assert!(!eng4.necked_stub_conflicts_with_routes(
            nb,
            &stub_l1,
            &[Some(other_stub_wrong_l), None],
            1
        ));
        let mut other_stub_exact = empty_other();
        other_stub_exact.stub_segments.push(StubSegment {
            seg: Segment::new(Point::mm(4.0, 5.45), Point::mm(5.0, 5.45)),
            layer: 1,
            width: Nm::from_mm(0.3),
        });
        assert!(!eng4.necked_stub_conflicts_with_routes(
            nb,
            &stub_l1,
            &[Some(other_stub_exact), None],
            1
        ));
        let mut other_stub_close = empty_other();
        other_stub_close.stub_segments.push(StubSegment {
            seg: Segment::new(Point::mm(4.0, 5.449), Point::mm(5.0, 5.449)),
            layer: 1,
            width: Nm::from_mm(0.3),
        });
        assert!(eng4.necked_stub_conflicts_with_routes(
            nb,
            &stub_l1,
            &[Some(other_stub_close), None],
            1
        ));

        // 4d. Foreign grid via: req_via = 0.1 + 0.3 + 0.2 = 0.6 mm.
        //     Disjoint spans (0..=0, 2..=3) right on stub -> false; covering spans (0..=1, 1..=2)
        //     at exact boundary (y = 5.6mm, row 28 on 0.2mm pitch) -> false; inside (y = 5.4mm, row 27) -> true.
        for bad_span in [(0, 0), (2, 3)] {
            let mut o = empty_other();
            o.vias.push((22, 25, bad_span.0, bad_span.1));
            assert!(!eng4_02.necked_stub_conflicts_with_routes(nb, &stub_l1, &[Some(o), None], 1));
        }
        for ok_span in [(0, 1), (1, 2)] {
            let mut o_exact = empty_other();
            o_exact.vias.push((22, 28, ok_span.0, ok_span.1)); // y = 5.6mm -> d == 0.6mm
            assert!(!eng4_02.necked_stub_conflicts_with_routes(
                nb,
                &stub_l1,
                &[Some(o_exact), None],
                1
            ));
            let mut o_close = empty_other();
            o_close.vias.push((22, 27, ok_span.0, ok_span.1)); // y = 5.4mm -> d == 0.4mm < 0.6mm
            assert!(eng4_02.necked_stub_conflicts_with_routes(
                nb,
                &stub_l1,
                &[Some(o_close), None],
                1
            ));
        }

        // 4e. Foreign seeded via: diam = 0.8mm (half = 0.4mm) -> req = 0.1 + 0.4 + 0.2 = 0.7mm.
        for bad_span in [(0, 0), (2, 3)] {
            let mut o = empty_other();
            o.seeded_vias.push((
                Point::mm(4.5, 5.0),
                Nm::from_mm(0.8),
                bad_span.0,
                bad_span.1,
            ));
            assert!(!eng4.necked_stub_conflicts_with_routes(nb, &stub_l1, &[Some(o), None], 1));
        }
        for ok_span in [(0, 1), (1, 2)] {
            let mut o_exact = empty_other();
            o_exact
                .seeded_vias
                .push((Point::mm(4.5, 5.7), Nm::from_mm(0.8), ok_span.0, ok_span.1));
            assert!(!eng4.necked_stub_conflicts_with_routes(
                nb,
                &stub_l1,
                &[Some(o_exact), None],
                1
            ));
            let mut o_close = empty_other();
            o_close.seeded_vias.push((
                Point::mm(4.5, 5.699),
                Nm::from_mm(0.8),
                ok_span.0,
                ok_span.1,
            ));
            assert!(eng4.necked_stub_conflicts_with_routes(
                nb,
                &stub_l1,
                &[Some(o_close), None],
                1
            ));
        }
    }

    #[test]
    fn collect_route_halo_cells_necked_stub_shrink_exact_boundaries_and_grid_edge() {
        // 11x11 grid at 0.25mm pitch (0..=2.5mm).
        let geom =
            GridGeom::try_new(Rect::from_mm(0.0, 0.0, 2.5, 2.5), 1, Nm::from_um(250)).unwrap();
        let empty_table = HaloTable {
            tt: Vec::new(),
            tv: Vec::new(),
            vt: Vec::new(),
            vv: Vec::new(),
            track_to_slash: Vec::new(),
            track_to_bslash: Vec::new(),
            slash_to_track: Vec::new(),
            bslash_to_track: Vec::new(),
            slash_to_via: Vec::new(),
            bslash_to_via: Vec::new(),
            via_to_slash: Vec::new(),
            via_to_bslash: Vec::new(),
        };

        // Active width = 0.8mm (half = 400um), necked stub width = 0.3mm (half = 150um) -> shrink = 250um.
        // Annulus stub_radii = (500um, 750um, 750um, 1000um) ->
        //   eff_in_tt = 250um, eff_out_tt = 500um; eff_in_tv = 500um, eff_out_tv = 750um.
        let active_w = Nm::from_um(800);
        let stub_w = Nm::from_um(300);
        let stub_seg = Segment::new(Point::mm(1.0, 1.25), Point::mm(1.5, 1.25));
        let route = NetRoute {
            net_id: NetId(1),
            rule_idx: 0,
            paths: Vec::new(),
            track_cells: Vec::new(),
            diag_slash_cells: Vec::new(),
            diag_bslash_cells: Vec::new(),
            vias: Vec::new(),
            stub_segments: vec![StubSegment {
                seg: stub_seg,
                layer: 0,
                width: stub_w,
            }],
            stub_check_cells: Vec::new(),
            necked_stub_checks: Vec::new(),
            seeded_vias: Vec::new(),
            seeded_geometry: None,
        };
        let (mut st, mut sv, mut ss, mut sb) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
        collect_route_halo_cells(
            geom,
            &route,
            Some(&empty_table),
            false,
            active_w,
            (500_000.0, 750_000.0, 750_000.0, 1_000_000.0),
            (0.0, 0.0, 0.0, 0.0),
            Nm::from_um(600),
            &mut st,
            &mut sv,
            &mut ss,
            &mut sb,
        );
        // On-segment cell (5, 5) has d=0 < eff_in_tt (250um) -> NOT in st or sv.
        assert!(!st.contains(&(geom.idx(5, 5, 0) as u32)));
        assert!(!sv.contains(&(geom.idx(5, 5, 0) as u32)));
        // Cell (5, 6) has d=250um == eff_in_tt, < eff_out_tt (500um) -> IN st, NOT in sv (d < 500um).
        assert!(st.contains(&(geom.idx(5, 6, 0) as u32)));
        assert!(!sv.contains(&(geom.idx(5, 6, 0) as u32)));
        // Cell (5, 7) has d=500um == eff_out_tt -> NOT in st (kills `< -> <=`), IN sv (d == eff_in_tv).
        assert!(!st.contains(&(geom.idx(5, 7, 0) as u32)));
        assert!(sv.contains(&(geom.idx(5, 7, 0) as u32)));
        // Cell (5, 8) has d=750um == eff_out_tv -> NOT in sv (kills `< -> <=`).
        assert!(!sv.contains(&(geom.idx(5, 8, 0) as u32)));
        // Diagonal squares at row 6 (y=1.5..1.75, ds=db=250um in [250, 500)) -> IN ss & sb.
        assert!(ss.contains(&(geom.idx(4, 6, 0) as u32)));
        assert!(sb.contains(&(geom.idx(4, 6, 0) as u32)));
        // Diagonal squares at row 7 (y=1.75..2.0, ds=db=500um == eff_out_tt) -> NOT in ss or sb (kills `< -> <=`).
        assert!(!ss.contains(&(geom.idx(4, 7, 0) as u32)));
        assert!(!sb.contains(&(geom.idx(4, 7, 0) as u32)));

        // Top-right corner stub at (2.5, 2.5) exercises `x + 1 < geom.nx && y + 1 < geom.ny`
        // (kills `< -> <=` and `+ -> *` on both bounds).
        let corner_route = NetRoute {
            stub_segments: vec![StubSegment {
                seg: Segment::new(Point::mm(2.25, 2.25), Point::mm(2.5, 2.5)),
                layer: 0,
                width: active_w,
            }],
            ..route
        };
        collect_route_halo_cells(
            geom,
            &corner_route,
            Some(&empty_table),
            false,
            active_w,
            (0.0, 300_000.0, 0.0, 300_000.0),
            (0.0, 0.0, 0.0, 0.0),
            Nm::from_um(600),
            &mut st,
            &mut sv,
            &mut ss,
            &mut sb,
        );
        for &sq in ss.iter().chain(&sb) {
            let c = geom.cell_of(sq as usize);
            assert!(c.x + 1 < geom.nx && c.y + 1 < geom.ny);
        }
        // Square (9, 9) IS valid (x+1=10 < 11, y+1=10 < 11) and must be present.
        assert!(ss.contains(&(geom.idx(9, 9, 0) as u32)));
        assert!(sb.contains(&(geom.idx(9, 9, 0) as u32)));

        // Pin-point corner hits on square (5, 5) = [1.25..1.50, 1.25..1.50] with radius 200um < 250um
        // kill `x + 1 -> x * 1` and `y + 1 -> y * 1` on p11, p10, and p01.
        for (p, expect_slash) in [
            (Point::mm(1.50, 1.50), true),  // p11 = (x+1, y+1)
            (Point::mm(1.50, 1.25), false), // p10 = (x+1, y)
            (Point::mm(1.25, 1.50), false), // p01 = (x, y+1)
        ] {
            let pt_route = NetRoute {
                stub_segments: vec![StubSegment {
                    seg: Segment::new(p, p),
                    layer: 0,
                    width: active_w,
                }],
                ..corner_route.clone()
            };
            collect_route_halo_cells(
                geom,
                &pt_route,
                Some(&empty_table),
                false,
                active_w,
                (0.0, 200_000.0, 0.0, 200_000.0),
                (0.0, 0.0, 0.0, 0.0),
                Nm::from_um(600),
                &mut st,
                &mut sv,
                &mut ss,
                &mut sb,
            );
            let sq55 = geom.idx(5, 5, 0) as u32;
            if expect_slash {
                assert!(ss.contains(&sq55), "p11 corner must stamp slash sq(5,5)");
            } else {
                assert!(
                    sb.contains(&sq55),
                    "p10/p01 corner at {p:?} must stamp bslash sq(5,5)"
                );
            }
        }
    }

    #[test]
    fn collect_route_halo_cells_expands_wider_ripupable_seeded_track_halos() {
        let geom = GridGeom {
            nx: 15,
            ny: 15,
            nl: 1,
            origin_x: 0,
            origin_y: 0,
            pitch: 250_000, // 0.25 mm
        };
        let empty_table =
            HaloTable::from_annuli((0.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0), 250_000.0);
        let active_w = Nm::from_um(200); // half = 100 um
        let wide_stub_w = Nm::from_um(800); // half = 400 um -> delta = +300 um
        let route = NetRoute {
            net_id: NetId(1),
            rule_idx: 0,
            paths: Vec::new(),
            track_cells: Vec::new(),
            diag_slash_cells: Vec::new(),
            diag_bslash_cells: Vec::new(),
            vias: Vec::new(),
            stub_segments: vec![StubSegment {
                seg: Segment::new(Point::mm(1.5, 1.5), Point::mm(2.0, 1.5)),
                layer: 0,
                width: wide_stub_w,
            }],
            stub_check_cells: Vec::new(),
            necked_stub_checks: Vec::new(),
            seeded_vias: Vec::new(),
            seeded_geometry: None,
        };
        let (mut st, mut sv, mut ss, mut sb) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());

        // 1. Base stamp (in = 0.0): eff_in must stay 0.0 (no unstamped centerline hole), while
        //    eff_out expands by +delta (+300 um): tt 400 -> 700 um, tv 600 -> 900 um.
        collect_route_halo_cells(
            geom,
            &route,
            Some(&empty_table),
            false,
            active_w,
            (0.0, 400_000.0, 0.0, 600_000.0),
            (0.0, 0.0, 0.0, 0.0),
            Nm::from_um(600),
            &mut st,
            &mut sv,
            &mut ss,
            &mut sb,
        );
        // Centerline (6, 6) at d=0 must be stamped in both track & via halos.
        assert!(st.contains(&(geom.idx(6, 6, 0) as u32)));
        assert!(sv.contains(&(geom.idx(6, 6, 0) as u32)));
        // (6, 8) at dy=500 um (in [400, 700) um) must be stamped in expanded track halo.
        assert!(st.contains(&(geom.idx(6, 8, 0) as u32)));
        // (6, 9) at dy=750 um (>= 700 um, < 900 um): outside track halo, inside via halo.
        assert!(!st.contains(&(geom.idx(6, 9, 0) as u32)));
        assert!(sv.contains(&(geom.idx(6, 9, 0) as u32)));
        // (6, 10) at dy=1000 um (>= 900 um): outside via halo.
        assert!(!sv.contains(&(geom.idx(6, 10, 0) as u32)));

        // 2. Annular stamp (in > 0.0): shifts both inner and outer bounds by +delta (+300 um):
        //    tt [400, 600) -> [700, 900) um; tv [600, 800) -> [900, 1100) um.
        collect_route_halo_cells(
            geom,
            &route,
            Some(&empty_table),
            false,
            active_w,
            (400_000.0, 600_000.0, 600_000.0, 800_000.0),
            (0.0, 0.0, 0.0, 0.0),
            Nm::from_um(600),
            &mut st,
            &mut sv,
            &mut ss,
            &mut sb,
        );
        assert!(!st.contains(&(geom.idx(6, 8, 0) as u32))); // 500 < 700
        assert!(st.contains(&(geom.idx(6, 9, 0) as u32))); // 750 in [700, 900)
        assert!(!st.contains(&(geom.idx(6, 10, 0) as u32))); // 1000 >= 900
        assert!(!sv.contains(&(geom.idx(6, 9, 0) as u32))); // 750 < 900
        assert!(sv.contains(&(geom.idx(6, 10, 0) as u32))); // 1000 in [900, 1100)
        assert!(!sv.contains(&(geom.idx(6, 11, 0) as u32))); // 1250 >= 1100

        // 3. Disabled single channel (`out == in == 0.0`) must NOT stamp even when `delta > 0`
        //    (kills `out_tt > in_tt` and `out_tv > in_tv` `> -> >=` mutants).
        collect_route_halo_cells(
            geom,
            &route,
            None,
            false,
            active_w,
            (0.0, 0.0, 0.0, 600_000.0),
            (0.0, 0.0, 0.0, 0.0),
            Nm::from_um(600),
            &mut st,
            &mut sv,
            &mut ss,
            &mut sb,
        );
        assert!(st.is_empty() && ss.is_empty() && sb.is_empty());
        assert!(!sv.is_empty());

        collect_route_halo_cells(
            geom,
            &route,
            None,
            false,
            active_w,
            (0.0, 400_000.0, 0.0, 0.0),
            (0.0, 0.0, 0.0, 0.0),
            Nm::from_um(600),
            &mut st,
            &mut sv,
            &mut ss,
            &mut sb,
        );
        assert!(!st.is_empty());
        assert!(sv.is_empty());
    }

    #[test]
    fn ortho_static_flags_and_monotonicity_for_cutout_keepout_and_pad_nearby() {
        use pcb_core::{DesignRules, Layer, LayerId, LayerRole, LayerSet, PadShape, Polygon};

        let mut b = Board::builder("ortho_static", Rect::from_mm(0.0, 0.0, 12.0, 12.0))
            .custom_layers(vec![
                Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
                Layer::with_role(LayerId(1), "B.Cu", LayerRole::Signal),
                Layer::with_role(LayerId(2), "J.Cu", LayerRole::Jumper),
            ])
            .rules(DesignRules {
                trace_width: Nm::from_mm(0.25),
                clearance: Nm::from_mm(0.20),
                edge_clearance: Nm::from_mm(0.30),
                ..Default::default()
            });
        let n_wide = b.add_net_with_rules("WIDE", Some(Nm::from_mm(0.50)), None);
        let n_obs = b.add_net("OBS");

        // Diamond cutout centered at (5.25, 5.25), tips at +-0.35mm:
        // - East edge (10,12)->(11,12) = (5.0,6.0)->(5.5,6.0): midpoint dist=0.40mm < edge_t=0.425mm,
        //   endpoints dist=0.4717mm >= 0.425mm!
        // - North edge (12,10)->(12,11) = (6.0,5.0)->(6.0,5.5): midpoint dist=0.40mm < 0.425mm,
        //   endpoints dist=0.4717mm >= 0.425mm!
        b.add_cutout(Polygon::new(vec![
            Point::mm(5.25, 4.90),
            Point::mm(5.60, 5.25),
            Point::mm(5.25, 5.60),
            Point::mm(4.90, 5.25),
        ]));

        // Thin L0-only keepout at midpoint of East edge (16,6)->(17,6) = (8.0,3.0)->(8.5,3.0)
        // and another at midpoint of North edge (18,16)->(18,17) = (9.0,8.0)->(9.0,8.5).
        b.add_keepout(
            "KO_E",
            Rect::from_mm(8.20, 2.95, 8.30, 3.05),
            LayerSet::Single(LayerId(0)),
        );
        b.add_keepout(
            "KO_N",
            Rect::from_mm(8.95, 8.20, 9.05, 8.30),
            LayerSet::Single(LayerId(0)),
        );
        // Keepout overlapping ONLY the right half (x in [2.25, 2.50]) of East edge (4,17)->(5,17)
        // at y=8.5 (offset 0.15mm north: clear at base 0.25mm, blocked at wide 0.50mm), and
        // symmetrically a North-edge wide-only keepout overlapping ONLY y in [2.25, 2.50] of
        // North edge (17,4)->(17,5) at x=8.5.
        b.add_keepout(
            "KO_WIDE_E",
            Rect::from_mm(2.25, 8.65, 2.50, 8.85),
            LayerSet::Single(LayerId(0)),
        );
        b.add_keepout(
            "KO_WIDE_N",
            Rect::from_mm(8.65, 2.25, 8.85, 2.50),
            LayerSet::Single(LayerId(0)),
        );

        // Partial-layer THT pad flashed only on L0 (shape d=1.0mm, drill=0.4mm) at (2.0, 2.0):
        // verifies PAD_EDGE_NEARBY on flashed L0 and unflashed barrel L1.
        b.add_pad(
            "P_THT",
            Point::mm(2.0, 2.0),
            PadShape::Circle {
                diameter: Nm::from_mm(1.0),
            },
            0,
            LayerSet::Single(LayerId(0)),
            Some(n_obs),
            Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.4))),
        );
        let _ = n_wide;
        let board = b.build();
        let cfg = GridConfig {
            pitch: Nm::from_mm(0.5),
            ..Default::default()
        };
        let mut eng = GridEngine::new(&board, &cfg).expect("engine");
        let base_w = board.rules.trace_width;
        let narrow_w = Nm::from_mm(0.15); // edge_t = 0.375mm < 0.40mm
        let wide_w = Nm::from_mm(0.50); // half_t = 0.25mm > 0.15mm

        // 1. Cutout East & North sagitta edges: both endpoints clear, edge blocked at base_w!
        let e_cut = eng.idx(10, 12, 0);
        let e_cut_end = eng.idx(11, 12, 0);
        assert!(!eng.is_static_track_blocked(e_cut));
        assert!(!eng.is_static_track_blocked(e_cut_end));
        assert!(eng.is_static_ortho_blocked(e_cut, true));
        assert!(!eng.is_static_ortho_blocked(e_cut, false));
        assert!(eng.is_ortho_statically_blocked(10, 12, 0, e_cut, true, base_w));
        assert!(!eng.is_ortho_statically_blocked(10, 12, 0, e_cut, true, narrow_w));
        assert!(eng.is_ortho_statically_blocked(10, 12, 0, e_cut, true, wide_w));

        let n_cut = eng.idx(12, 10, 0);
        let n_cut_end = eng.idx(12, 11, 0);
        assert!(!eng.is_static_track_blocked(n_cut));
        assert!(!eng.is_static_track_blocked(n_cut_end));
        assert!(eng.is_static_ortho_blocked(n_cut, false));
        assert!(!eng.is_static_ortho_blocked(n_cut, true));
        assert!(eng.is_ortho_statically_blocked(12, 10, 0, n_cut, false, base_w));
        assert!(!eng.is_ortho_statically_blocked(12, 10, 0, n_cut, false, narrow_w));

        // 2. Keepout East & North sagitta edges on L0 only (L1 clear, Jumper L2 disallowed).
        //    Also verify `active_w < base_w` with `base_flag == true` still returns `true` when
        //    the narrower trace STILL intersects the keepout (kills `Less if !base_flag` mutant!).
        let ko_e_l0 = eng.idx(16, 6, 0);
        let ko_e_l1 = eng.idx(16, 6, 1);
        assert!(!eng.is_static_track_blocked(ko_e_l0));
        assert!(!eng.is_static_track_blocked(eng.idx(17, 6, 0)));
        assert!(eng.is_ortho_statically_blocked(16, 6, 0, ko_e_l0, true, base_w));
        assert!(eng.is_ortho_statically_blocked(16, 6, 0, ko_e_l0, true, narrow_w));
        assert!(!eng.is_ortho_statically_blocked(16, 6, 1, ko_e_l1, true, base_w));
        assert!(eng.is_ortho_statically_blocked(16, 6, 2, eng.idx(16, 6, 2), true, base_w));

        let ko_n_l0 = eng.idx(18, 16, 0);
        let ko_n_l1 = eng.idx(18, 16, 1);
        assert!(!eng.is_static_track_blocked(ko_n_l0));
        assert!(!eng.is_static_track_blocked(eng.idx(18, 17, 0)));
        assert!(eng.is_ortho_statically_blocked(18, 16, 0, ko_n_l0, false, base_w));
        assert!(eng.is_ortho_statically_blocked(18, 16, 0, ko_n_l0, false, narrow_w));
        assert!(!eng.is_ortho_statically_blocked(18, 16, 1, ko_n_l1, false, base_w));

        // 3. Monotonicity on KO_WIDE_E & KO_WIDE_N: base_flag == false at 0.25mm, true at 0.50mm,
        //    false at 0.15mm (kills `ex + 1 -> ex - 1 / ex * 1` and `ey + 1 -> ey - 1 / ey * 1`!).
        let kwe_idx = eng.idx(4, 17, 0);
        assert!(!eng.is_static_ortho_blocked(kwe_idx, true));
        assert!(!eng.is_ortho_statically_blocked(4, 17, 0, kwe_idx, true, base_w));
        assert!(!eng.is_ortho_statically_blocked(4, 17, 0, kwe_idx, true, narrow_w));
        assert!(eng.is_ortho_statically_blocked(4, 17, 0, kwe_idx, true, wide_w));

        let kwn_idx = eng.idx(17, 4, 0);
        assert!(!eng.is_static_ortho_blocked(kwn_idx, false));
        assert!(!eng.is_ortho_statically_blocked(17, 4, 0, kwn_idx, false, base_w));
        assert!(!eng.is_ortho_statically_blocked(17, 4, 0, kwn_idx, false, narrow_w));
        assert!(eng.is_ortho_statically_blocked(17, 4, 0, kwn_idx, false, wide_w));

        // 3b. Wide trace board-margin check on cutout-only board (outline_indexed=None) and
        //     non-rect-outline-only board (cutouts_indexed empty) kills `edge_clearance + half_t`,
        //     `outline_indexed.is_some() || !cutouts_indexed.is_empty()` mutants.
        // Cutout top vertex is at (5.25, 5.60): edge (10,12)->(11,12) at y=6.0 has d=0.40mm.
        // Make a second wide trace test on an edge at y=6.1? With pitch=0.5, let's test wide_w=0.60
        // on a non-rect outline (chamfered corner) with NO cutouts, and cutout with NO outline_polygon!
        let mut b_cut_only = Board::builder("cut_only", Rect::from_mm(0.0, 0.0, 10.0, 10.0))
            .layers(1)
            .rules(DesignRules {
                trace_width: Nm::from_mm(0.20),
                edge_clearance: Nm::from_mm(0.30),
                ..Default::default()
            });
        // Cutout top at y=4.55 -> East edge (8,10)->(9,10) at y=5.0 has margin 0.45mm:
        // base_edge_t = 0.30 + 0.10 = 0.40mm (clear!), wide (0.40mm) edge_t = 0.30 + 0.20 = 0.50mm (blocked!)
        b_cut_only.add_cutout(Polygon::new(vec![
            Point::mm(4.25, 4.0),
            Point::mm(4.60, 4.25),
            Point::mm(4.25, 4.55),
            Point::mm(3.90, 4.25),
        ]));
        let board_cut = b_cut_only.build();
        let eng_cut = GridEngine::new(&board_cut, &cfg).expect("eng_cut");
        let e_cut_wide = eng_cut.idx(8, 10, 0);
        assert!(!eng_cut.is_static_ortho_blocked(e_cut_wide, true));
        assert!(eng_cut.is_ortho_statically_blocked(8, 10, 0, e_cut_wide, true, Nm::from_mm(0.40)));

        // 5-vertex non-rectangular outer polygon spanning [0..10, 0..10] with a recessed bottom
        // notch at y = 0.05 across x in [1.0, 9.0]: East edge (4,1)->(5,1) at y=0.50 has exact
        // margin = 0.45mm -> clear at base_edge_t=0.40mm, blocked at wide (0.40mm) edge_t=0.50mm!
        let b_poly_only = Board::builder("poly_only", Rect::from_mm(0.0, 0.0, 10.0, 10.0))
            .layers(1)
            .rules(DesignRules {
                trace_width: Nm::from_mm(0.20),
                edge_clearance: Nm::from_mm(0.30),
                ..Default::default()
            })
            .outline_polygon(Polygon::new(vec![
                Point::mm(0.0, 0.0),
                Point::mm(1.0, 0.0),
                Point::mm(1.0, 0.05),
                Point::mm(9.0, 0.05),
                Point::mm(9.0, 0.0),
                Point::mm(10.0, 0.0),
                Point::mm(10.0, 10.0),
                Point::mm(0.0, 10.0),
            ]));
        let board_poly = b_poly_only.build();
        let eng_poly = GridEngine::new(&board_poly, &cfg).expect("eng_poly");
        let e_poly_wide = eng_poly.idx(4, 1, 0);
        assert!(!eng_poly.is_static_ortho_blocked(e_poly_wide, true));
        assert!(eng_poly.is_ortho_statically_blocked(
            4,
            1,
            0,
            e_poly_wide,
            true,
            Nm::from_mm(0.40)
        ));

        // 4. Exact edge_nearby_reach_nm arithmetic (kills `+ -> - / *` and `* -> + / /` mutants).
        assert_eq!(
            edge_nearby_reach_nm(Nm(200_000), Nm(150_000), 500_000),
            100_000.0 + 150_000.0 + 353_554.0
        );

        // 4. PAD_EDGE_NEARBY: max_w=0.50 -> half=0.25, max_clr=0.20, pitch/sqrt(2)=0.3536 -> reach=0.8036mm
        //    Flashed L0 (r=0.50mm): total center reach = 1.3036mm -> (6,4) dx=1.0mm stamped, (7,4) dx=1.5mm clear.
        //    Unflashed L1 (drill r=0.20mm): total center reach = 1.0036mm -> (6,4) dx=1.0mm stamped, (7,4) dx=1.5mm clear.
        assert_ne!(eng.static_flags[eng.idx(6, 4, 0)] & PAD_EDGE_NEARBY, 0);
        assert_eq!(eng.static_flags[eng.idx(7, 4, 0)] & PAD_EDGE_NEARBY, 0);
        assert_ne!(eng.static_flags[eng.idx(6, 4, 1)] & PAD_EDGE_NEARBY, 0);
        assert_eq!(eng.static_flags[eng.idx(7, 4, 1)] & PAD_EDGE_NEARBY, 0);
        // Far open cell has neither proximity bit set.
        assert_eq!(
            eng.static_flags[eng.idx(20, 20, 0)] & (PAD_EDGE_NEARBY | FIXED_EDGE_NEARBY),
            0
        );

        // 5. Monotonicity fast-path cache short-circuits in `is_ortho_statically_blocked`:
        //    Synthetically diverge `STATIC_ORTHO_E_BLOCKED` from exact geometry so each
        //    `Ordering::{Equal, Greater if base_flag, Less if !base_flag}` branch is proven active.
        let open_e = eng.idx(20, 20, 0);
        // Clear open cell with `base_flag == false`: `active_w > base_w` must NOT short-circuit to true.
        assert!(!eng.is_ortho_statically_blocked(20, 20, 0, open_e, true, wide_w));
        // Set synthetic flag on open cell (`base_flag == true`, exact geometry == false):
        eng.static_flags[open_e] |= STATIC_ORTHO_E_BLOCKED;
        assert!(eng.is_ortho_statically_blocked(20, 20, 0, open_e, true, base_w));
        assert!(eng.is_ortho_statically_blocked(20, 20, 0, open_e, true, wide_w));
        assert!(!eng.is_ortho_statically_blocked(20, 20, 0, open_e, true, narrow_w));
        eng.static_flags[open_e] &= !STATIC_ORTHO_E_BLOCKED;
        // Clear synthetic flag on keepout-blocked edge (`base_flag == false`, exact geometry == true):
        eng.static_flags[ko_e_l0] &= !STATIC_ORTHO_E_BLOCKED;
        assert!(!eng.is_ortho_statically_blocked(16, 6, 0, ko_e_l0, true, base_w));
        assert!(!eng.is_ortho_statically_blocked(16, 6, 0, ko_e_l0, true, narrow_w));
    }

    #[test]
    fn tighter_netclass_clearance_honored_without_pulling_down_default_anchor() {
        use pcb_core::DesignRules;
        use pcb_harness::{HarnessConfig, Scenario, run_scenario};

        let mut b = Board::builder("tighter_clr", Rect::from_mm(0.0, 0.0, 14.0, 8.0))
            .layers(1)
            .rules(DesignRules {
                trace_width: Nm::from_mm(0.25),
                min_trace_width: Some(Nm::from_mm(0.125)),
                clearance: Nm::from_mm(0.40),
                min_clearance: Some(Nm::from_mm(0.10)),
                edge_clearance: Nm::from_mm(0.30),
                ..Default::default()
            });
        let n_def = b.add_net("DEF");
        let n_t1 = b.add_net_with_rules("TIGHT_1", None, Some(Nm::from_mm(0.10)));
        let n_t2 = b.add_net_with_rules("TIGHT_2", None, Some(Nm::from_mm(0.15)));
        let n_hv = b.add_net_with_rules("HV", None, Some(Nm::from_mm(0.60)));

        // Narrow single-layer corridor [y = 3.60..4.65] (1.05 mm clear) between two keepout walls:
        // Two 0.25 mm tracks at y = 3.75 mm and y = 4.25 mm sit 0.50 mm center-to-center = 0.25 mm
        // edge-to-edge clearance: LEGAL under max(0.10, 0.15) = 0.15 mm, IMPOSSIBLE under clamped
        // rules.clearance = 0.40 mm (which requires 0.65 mm center-to-center, exceeding the 2 legal
        // grid rows y=3.75, 4.00, 4.25, 4.50 -> max separation 0.75 mm wait: tighten wall to
        // [3.60..4.40] so ONLY y=3.75 and y=4.25 (0.50 mm apart) fit inside the corridor!).
        b.add_keepout(
            "WALL_BOT",
            Rect::from_mm(4.0, 0.0, 10.0, 3.60),
            pcb_core::LayerSet::Single(LayerId(0)),
        );
        b.add_keepout(
            "WALL_TOP",
            Rect::from_mm(4.0, 4.40, 10.0, 8.0),
            pcb_core::LayerSet::Single(LayerId(0)),
        );
        b.add_smd_circle_pad(
            "T1_A",
            Point::mm(2.0, 3.75),
            Nm::from_mm(0.30),
            LayerId(0),
            Some(n_t1),
        );
        b.add_smd_circle_pad(
            "T1_B",
            Point::mm(12.0, 3.75),
            Nm::from_mm(0.30),
            LayerId(0),
            Some(n_t1),
        );
        b.add_smd_circle_pad(
            "T2_A",
            Point::mm(2.0, 4.25),
            Nm::from_mm(0.30),
            LayerId(0),
            Some(n_t2),
        );
        b.add_smd_circle_pad(
            "T2_B",
            Point::mm(12.0, 4.25),
            Nm::from_mm(0.30),
            LayerId(0),
            Some(n_t2),
        );
        let board = b.build();
        board.validate().expect("valid board");

        let cfg = GridConfig {
            pitch: Nm::from_mm(0.25),
            ..Default::default()
        };
        let eng = GridEngine::new(&board, &cfg).expect("engine");
        assert_eq!(eng.base_w, board.rules.trace_width);
        assert_eq!(eng.base_c, board.rules.clearance);

        let r_def = eng.rule_index_for_net(n_def);
        let r_t1 = eng.rule_index_for_net(n_t1);
        let r_t2 = eng.rule_index_for_net(n_t2);
        let r_hv = eng.rule_index_for_net(n_hv);
        assert_eq!(eng.rule_halos[r_def].clearance, Nm::from_mm(0.40));
        assert_eq!(eng.rule_halos[r_t1].clearance, Nm::from_mm(0.10));
        assert_eq!(eng.rule_halos[r_t2].clearance, Nm::from_mm(0.15));
        assert_eq!(eng.rule_halos[r_hv].clearance, Nm::from_mm(0.60));
        assert!(!eng.needs_pairwise_delta(r_def));
        assert!(eng.needs_pairwise_delta(r_t1));
        assert!(eng.needs_pairwise_delta(r_t2));
        assert!(eng.needs_pairwise_delta(r_hv));

        // End-to-end GridRouter + DRC must route both tighter-clearance nets through the corridor
        // at <= 0.25 mm edge-to-edge separation (< 0.40 mm default clearance) with 0 DRC violations.
        let router = GridRouter::new(cfg);
        let routed = router.route(&board).expect("tighter-clearance route");
        let outcome = run_scenario(
            &router,
            &Scenario {
                id: "tighter_clr_corridor",
                description: "tighter named netclass clearances route cleanly in tight corridor",
                board,
            },
            &HarnessConfig {
                output_dir: None,
                ..Default::default()
            },
        );
        assert!(outcome.error.is_none(), "error: {:?}", outcome.error);
        assert!(
            outcome.drc.is_clean(),
            "expected clean DRC under tighter netclass clearance, got: {:?}",
            outcome.drc.violations
        );
        let sol = &routed.solution;
        let t1_segs: Vec<Segment> = sol
            .tracks
            .iter()
            .filter(|t| t.net == n_t1)
            .map(Track::segment)
            .collect();
        let t2_segs: Vec<Segment> = sol
            .tracks
            .iter()
            .filter(|t| t.net == n_t2)
            .map(Track::segment)
            .collect();
        let min_edge_gap = t1_segs
            .iter()
            .flat_map(|&s1| {
                t2_segs
                    .iter()
                    .map(move |&s2| segment_to_segment_distance_nm(s1, s2) - 250_000.0)
            })
            .fold(f64::INFINITY, f64::min);
        assert!(
            (150_000.0 - 1.0..400_000.0).contains(&min_edge_gap),
            "expected tighter gap in [0.15mm, 0.40mm), got {} um",
            min_edge_gap / 1000.0
        );
    }

    #[test]
    fn narrow_and_tight_anchor_minus_core_subtraction_matches_brute_force_oracle() {
        use pcb_core::DesignRules;

        // Board covering ALL quadrants of `(active_w, active_clr)` vs `(base_w=0.40mm, base_c=0.30mm)`:
        // - DEFAULT:       (0.40, 0.30)
        // - NARROW:        (0.10, 0.30)  -> track shrinks, via unchanged
        // - TIGHT:         (0.40, 0.10)  -> track & via both shrink against tight nets
        // - NARROW_TIGHT:  (0.10, 0.10)  -> deep shrink on both track & via
        // - NARROW_HV_MIX: (0.10, 0.40)  -> track shrinks (-0.05mm) while via EXPANDS (+0.10mm) vs DEFAULT!
        // - WIDE_TIGHT_MIX:(0.90, 0.10)  -> track EXPANDS (+0.05mm) while via SHRINKS (-0.20mm) vs TIGHT!
        // - WIDE_HV:       (0.80, 0.50)  -> pure expand on both track & via
        let mut b = Board::builder("sub_oracle", Rect::from_mm(0.0, 0.0, 8.0, 8.0))
            .layers(2)
            .rules(DesignRules {
                trace_width: Nm::from_mm(0.40),
                min_trace_width: Some(Nm::from_mm(0.10)),
                clearance: Nm::from_mm(0.30),
                min_clearance: Some(Nm::from_mm(0.10)),
                via_diameter: Nm::from_mm(0.60),
                via_drill: Nm::from_mm(0.30),
                edge_clearance: Nm::from_mm(0.20),
                ..Default::default()
            });
        let n_def = b.add_net("DEF");
        let n_narrow = b.add_net_with_rules("NARROW", Some(Nm::from_mm(0.10)), None);
        let n_tight = b.add_net_with_rules("TIGHT", None, Some(Nm::from_mm(0.10)));
        let n_nt = b.add_net_with_rules("NT", Some(Nm::from_mm(0.10)), Some(Nm::from_mm(0.10)));
        let n_nhv = b.add_net_with_rules("NHV", Some(Nm::from_mm(0.10)), Some(Nm::from_mm(0.40)));
        let n_wt = b.add_net_with_rules("WT", Some(Nm::from_mm(0.90)), Some(Nm::from_mm(0.10)));
        let n_whv = b.add_net_with_rules("WHV", Some(Nm::from_mm(0.80)), Some(Nm::from_mm(0.50)));
        let all_nets = [n_def, n_narrow, n_tight, n_nt, n_nhv, n_wt, n_whv];
        let board = b.build();
        board.validate().expect("valid oracle board");

        let cfg = GridConfig {
            pitch: Nm::from_mm(0.25),
            ..Default::default()
        };
        let mut eng = GridEngine::new(&board, &cfg).expect("engine");
        let geom = eng.geom;
        let pitch_f = geom.pitch as f64;
        let via_d = board.rules.via_diameter;

        // Build a rich multi-feature route with overlapping adjacent track cells (exercising
        // multi-cell self-overlap!), both `/` and `\` diagonals, a grid via, full & necked stubs,
        // and an oversized off-grid seeded via.
        let make_rich_route = |net_id: NetId, rule_idx: usize, active_w: Nm| NetRoute {
            net_id,
            rule_idx,
            paths: Vec::new(),
            track_cells: vec![
                geom.idx(10, 10, 0),
                geom.idx(11, 10, 0),
                geom.idx(12, 10, 0),
                geom.idx(12, 11, 0),
            ],
            diag_slash_cells: vec![geom.idx(13, 12, 0)],
            diag_bslash_cells: vec![geom.idx(15, 12, 0)],
            vias: vec![(16, 16, 0, 1)],
            stub_segments: vec![
                StubSegment {
                    seg: Segment::new(Point::mm(2.5, 2.5), Point::mm(2.12, 2.63)),
                    layer: 0,
                    width: active_w,
                },
                StubSegment {
                    seg: Segment::new(Point::mm(3.0, 2.75), Point::mm(3.38, 2.88)),
                    layer: 0,
                    width: Nm::from_mm(0.10).min(active_w),
                },
            ],
            stub_check_cells: Vec::new(),
            necked_stub_checks: Vec::new(),
            seeded_vias: vec![(Point::mm(5.12, 5.13), Nm::from_mm(0.80), 0, 1)],
            seeded_geometry: None,
        };

        // Helper: independent exact single-net occupancy bitsets for route A against active rule B.
        let brute_exact_occ = |route_a: &NetRoute, w_a: Nm, c_a: Nm, w_b: Nm, c_b: Nm| {
            let eff_c = c_a.max(c_b).0 as f64;
            let req_tt = w_a.half_f64() + w_b.half_f64() + eff_c;
            let req_tv = w_a.half_f64() + via_d.half_f64() + eff_c;
            let req_vt = via_d.half_f64() + w_b.half_f64() + eff_c;
            let req_vv = via_d.0 as f64 + eff_c;
            let exact_table = HaloTable::from_annuli(
                (0.0, 0.0, 0.0, 0.0),
                (req_tt, req_tv, req_vt, req_vv),
                pitch_f,
            );
            let (mut et, mut ev, mut es, mut eb) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
            collect_route_halo_cells(
                geom,
                route_a,
                Some(&exact_table),
                true,
                w_a,
                (0.0, req_tt, 0.0, req_tv),
                (0.0, req_vt, 0.0, req_vv),
                via_d,
                &mut et,
                &mut ev,
                &mut es,
                &mut eb,
            );
            let total = geom.total_cells();
            let to_mask = |v: &[u32]| {
                let mut m = vec![false; total];
                for &id in v {
                    m[id as usize] = true;
                }
                m
            };
            (to_mask(&et), to_mask(&ev), to_mask(&es), to_mask(&eb))
        };

        for &net_a in &all_nets {
            let rule_a = eng.rule_index_for_net(net_a);
            let w_a = eng.rule_halos[rule_a].trace_width;
            let c_a = eng.rule_halos[rule_a].clearance;
            let route_a = make_rich_route(net_a, rule_a, w_a);
            eng.stamp_net(&route_a, 1);

            let snap_t = eng.occ_track.clone();
            let snap_v = eng.occ_via.clone();
            let snap_s = eng.occ_diag_slash.clone();
            let snap_b = eng.occ_diag_bslash.clone();
            let routes = vec![Some(route_a.clone()), None];

            for &net_b in &all_nets {
                let rule_b = eng.rule_index_for_net(net_b);
                let w_b = eng.rule_halos[rule_b].trace_width;
                let c_b = eng.rule_halos[rule_b].clearance;

                eng.apply_annular_net_deltas(&routes, 1, rule_b);
                let (exp_t, exp_v, exp_s, exp_b) = brute_exact_occ(&route_a, w_a, c_a, w_b, c_b);

                for id in 0..geom.total_cells() {
                    assert_eq!(
                        eng.occ_track[id] > 0,
                        exp_t[id],
                        "occ_track mismatch A={net_a} B={net_b} at {:?} (occ={})",
                        geom.cell_of(id),
                        eng.occ_track[id]
                    );
                    assert_eq!(
                        eng.occ_via[id] > 0,
                        exp_v[id],
                        "occ_via mismatch A={net_a} B={net_b} at {:?} (occ={})",
                        geom.cell_of(id),
                        eng.occ_via[id]
                    );
                    assert_eq!(
                        eng.occ_diag_slash[id] > 0,
                        exp_s[id],
                        "occ_diag_slash mismatch A={net_a} B={net_b} at {:?} (occ={})",
                        geom.cell_of(id),
                        eng.occ_diag_slash[id]
                    );
                    assert_eq!(
                        eng.occ_diag_bslash[id] > 0,
                        exp_b[id],
                        "occ_diag_bslash mismatch A={net_a} B={net_b} at {:?} (occ={})",
                        geom.cell_of(id),
                        eng.occ_diag_bslash[id]
                    );
                }

                eng.rollback_annular_net_deltas();
                assert_eq!(eng.occ_track, snap_t);
                assert_eq!(eng.occ_via, snap_v);
                assert_eq!(eng.occ_diag_slash, snap_s);
                assert_eq!(eng.occ_diag_bslash, snap_b);
                assert!(eng.temp_net_occ_t.is_empty());
                assert!(eng.temp_net_occ_v.is_empty());
                assert!(eng.temp_net_occ_slash.is_empty());
                assert!(eng.temp_net_occ_bslash.is_empty());
                assert!(eng.temp_net_sub_t.is_empty());
                assert!(eng.temp_net_sub_v.is_empty());
                assert!(eng.temp_net_sub_slash.is_empty());
                assert!(eng.temp_net_sub_bslash.is_empty());
            }

            eng.stamp_net(&route_a, -1);
            assert!(eng.occ_track.iter().all(|&x| x == 0));
            assert!(eng.occ_via.iter().all(|&x| x == 0));
            assert!(eng.occ_diag_slash.iter().all(|&x| x == 0));
            assert!(eng.occ_diag_bslash.iter().all(|&x| x == 0));
        }
    }

    #[test]
    fn narrow_net_does_not_trigger_default_net_restamping_and_zero_offset_tables_skip_lattice() {
        use pcb_core::DesignRules;

        // Board modeled on fixtures' .kicad_pro rules: default 0.250 mm, clearance 0.200 mm,
        // via 0.600 mm, pitch 0.250 mm, plus 1 narrow net at 0.127 mm (zero discrete shrink
        // offsets: [388.5, 450.0) um crosses no lattice shell!) and 1 slightly wider net at
        // 0.280 mm (zero discrete add offsets: [450.0, 465.0) um crosses no lattice shell!).
        let mut b = Board::builder("no_restamp", Rect::from_mm(0.0, 0.0, 16.0, 14.0))
            .layers(2)
            .rules(DesignRules {
                trace_width: Nm::from_um(250),
                min_trace_width: Some(Nm::from_um(127)),
                clearance: Nm::from_um(200),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                edge_clearance: Nm::from_um(300),
                ..Default::default()
            });
        let mut def_nets = Vec::new();
        for i in 0..6 {
            let nid = b.add_net(format!("D{i}"));
            let y = 2.0 + i as f64 * 1.5;
            b.add_smd_circle_pad(
                format!("D{i}_A"),
                Point::mm(2.0, y),
                Nm::from_mm(0.5),
                LayerId(0),
                Some(nid),
            );
            b.add_smd_circle_pad(
                format!("D{i}_B"),
                Point::mm(14.0, y),
                Nm::from_mm(0.5),
                LayerId(0),
                Some(nid),
            );
            def_nets.push(nid);
        }
        let n_narrow = b.add_net_with_rules("NARROW_127", Some(Nm::from_um(127)), None);
        b.add_smd_circle_pad(
            "NK_A",
            Point::mm(2.0, 11.5),
            Nm::from_mm(0.5),
            LayerId(0),
            Some(n_narrow),
        );
        b.add_smd_circle_pad(
            "NK_B",
            Point::mm(14.0, 11.5),
            Nm::from_mm(0.5),
            LayerId(0),
            Some(n_narrow),
        );
        let n_slight_wide = b.add_net_with_rules("SLIGHT_WIDE", Some(Nm::from_um(280)), None);
        let board = b.build();
        board.validate().expect("valid board");

        let cfg = GridConfig {
            pitch: Nm::from_um(250),
            ..Default::default()
        };
        let mut eng = GridEngine::new(&board, &cfg).expect("engine");

        // 1. Default anchor is NOT pulled down by the narrow net.
        assert_eq!(eng.base_w, Nm::from_um(250));
        assert_eq!(eng.base_c, Nm::from_um(200));

        let r_def = eng.rule_index_for_net(def_nets[0]);
        let r_narrow = eng.rule_index_for_net(n_narrow);
        let r_slight = eng.rule_index_for_net(n_slight_wide);
        assert!(!eng.needs_pairwise_delta(r_def));
        assert!(eng.needs_pairwise_delta(r_narrow));
        assert!(eng.needs_pairwise_delta(r_slight));

        // 2. Split discrete-table emptiness vs continuous stub presence:
        let ann_sub = &eng.pairwise_annuli[r_def][r_narrow];
        assert!(ann_sub.sub_track_table_is_empty);
        assert!(ann_sub.has_sub_continuous);
        let ann_add = &eng.pairwise_annuli[r_def][r_slight];
        assert!(ann_add.add_table_is_empty);
        assert!(ann_add.has_add_continuous);

        // 3. Default nets do ZERO annular delta calls; zero-offset narrow & slight-wide nets do
        //    ZERO lattice scans even when routes contain both lattice cells and off-grid stubs!
        //    Also test lattice-only route (0 collect calls!), stub-only route (collects only the
        //    matching add/sub side, never the opposite side), and seeded-via-only route!
        let route_lattice_only = NetRoute {
            net_id: def_nets[0],
            rule_idx: r_def,
            paths: Vec::new(),
            track_cells: vec![eng.idx(8, 8, 0), eng.idx(9, 8, 0)],
            diag_slash_cells: Vec::new(),
            diag_bslash_cells: Vec::new(),
            vias: Vec::new(),
            stub_segments: Vec::new(),
            stub_check_cells: Vec::new(),
            necked_stub_checks: Vec::new(),
            seeded_vias: Vec::new(),
            seeded_geometry: None,
        };
        eng.stamp_net(&route_lattice_only, 1);
        let routes_lat = vec![Some(route_lattice_only.clone()), None];

        // Default net: 0 delta calls, 0 collect calls, 0 lattice scans.
        eng.apply_annular_net_deltas(&routes_lat, 1, r_def);
        assert_eq!(eng.total_annular_delta_calls, 0);
        assert_eq!(eng.total_annular_collect_calls, 0);
        assert_eq!(eng.total_annular_lattice_scans, 0);
        eng.rollback_annular_net_deltas();

        // Narrow 0.127mm and slight-wide 0.280mm against lattice-only route: 0 collect calls, 0 lattice scans!
        eng.apply_annular_net_deltas(&routes_lat, 1, r_narrow);
        assert_eq!(eng.total_annular_delta_calls, 1);
        assert_eq!(eng.total_annular_collect_calls, 0);
        assert_eq!(eng.total_annular_lattice_scans, 0);
        eng.rollback_annular_net_deltas();

        eng.apply_annular_net_deltas(&routes_lat, 1, r_slight);
        assert_eq!(eng.total_annular_collect_calls, 0);
        assert_eq!(eng.total_annular_lattice_scans, 0);
        eng.rollback_annular_net_deltas();
        eng.stamp_net(&route_lattice_only, -1);

        // Stub-only route (no seeded_vias): narrow runs sub-only (1 collect, 0 core scans when
        // stub is centered on grid so [388.5, 450) hits 0 cells); slight-wide runs add-only (1 collect)!
        let stub_seg = Segment::new(Point::mm(6.0, 6.0), Point::mm(6.0, 6.0));
        let route_stub_only = NetRoute {
            stub_segments: vec![StubSegment {
                seg: stub_seg,
                layer: 0,
                width: Nm::from_um(250),
            }],
            ..route_lattice_only.clone()
        };
        eng.stamp_net(&route_stub_only, 1);
        let routes_stub = vec![Some(route_stub_only.clone()), None];

        eng.apply_annular_net_deltas(&routes_stub, 1, r_narrow);
        assert_eq!(eng.total_annular_collect_calls, 1);
        assert_eq!(eng.total_annular_lattice_scans, 0);
        assert_eq!(eng.total_sub_core_scans, 0);
        eng.rollback_annular_net_deltas();

        eng.apply_annular_net_deltas(&routes_stub, 1, r_slight);
        assert_eq!(eng.total_annular_collect_calls, 2);
        assert_eq!(eng.total_annular_lattice_scans, 0);
        eng.rollback_annular_net_deltas();
        eng.stamp_net(&route_stub_only, -1);

        // Off-grid stub placed so ONLY diagonal slash/bslash or track cells land in [388.5, 450):
        // Point (6.0, 6.0) -> (6.0, 6.0) shifted by (0.09, 0.0) so (22, 24) at x=5.50 has d=590um,
        // (26, 24) at x=6.50 has d=410um in [388.5, 450)! That triggers 1 core scan.
        let route_stub_hit = NetRoute {
            stub_segments: vec![StubSegment {
                seg: Segment::new(Point::mm(6.09, 6.0), Point::mm(6.09, 6.0)),
                layer: 0,
                width: Nm::from_um(250),
            }],
            ..route_lattice_only
        };
        eng.stamp_net(&route_stub_hit, 1);
        let routes_hit = vec![Some(route_stub_hit.clone()), None];
        eng.apply_annular_net_deltas(&routes_hit, 1, r_narrow);
        assert_eq!(eng.total_sub_core_scans, 1);
        assert_eq!(eng.occ_track[eng.idx(26, 24, 0)], 0);
        eng.rollback_annular_net_deltas();
        assert_eq!(eng.occ_track[eng.idx(26, 24, 0)], 1);
        eng.stamp_net(&route_stub_hit, -1);

        // 4. Full PathFinder run on 6 default nets + 1 narrow 0.127 mm net:
        //    Only the 1 narrow net ever enters `apply_annular_net_deltas` (2 calls on a 1-iter
        //    converged run: routing pass + convergence pass), with 0 lattice scans!
        let mut eng_run = GridEngine::new(&board, &cfg).expect("engine");
        let outcome = eng_run.run(None).expect("run");
        assert_eq!(outcome.iterations, 1);
        assert_eq!(
            eng_run.total_annular_delta_calls, 2,
            "only the single narrow net (routing + convergence pass) should invoke annular deltas"
        );
        assert_eq!(
            eng_run.total_annular_lattice_scans, 0,
            "0.127 mm narrow net at 0.25 mm pitch has empty discrete table and must skip lattice scans"
        );
    }

    #[test]
    fn clearance_predicates_sorted_diff_and_non_empty_lattice_scan_counters() {
        use pcb_core::DesignRules;

        // 1. Direct unit tests for `can_expand_track_clearance`, `can_expand_any_clearance`, and
        //    `can_shrink_track_clearance` across exact boundaries (kills `-> true`, `> -> >=`,
        //    `+ -> *`, `+ -> -`).
        let bw = Nm::from_um(400); // half = 200
        let bc = Nm::from_um(300); // base sum = 500
        assert!(!can_expand_track_clearance(bw, bc, bw, bc));
        assert!(!can_expand_any_clearance(bw, bc, bw, bc));
        assert!(!can_shrink_track_clearance(bw, bc, bw, bc));
        // Narrow + elevated clearance whose sum == base sum (100/2 + 450 = 500 == 200 + 300):
        assert!(!can_expand_track_clearance(
            Nm::from_um(100),
            Nm::from_um(450),
            bw,
            bc
        ));
        assert!(can_expand_any_clearance(
            Nm::from_um(100),
            Nm::from_um(450),
            bw,
            bc
        ));
        assert!(can_shrink_track_clearance(
            Nm::from_um(100),
            Nm::from_um(450),
            bw,
            bc
        ));
        // Narrow + elevated clearance strictly exceeding base sum (100/2 + 460 = 510 > 500):
        assert!(can_expand_track_clearance(
            Nm::from_um(100),
            Nm::from_um(460),
            bw,
            bc
        ));
        // Pure narrow (100, 300): never expands, shrinks.
        assert!(!can_expand_track_clearance(Nm::from_um(100), bc, bw, bc));
        assert!(!can_expand_any_clearance(Nm::from_um(100), bc, bw, bc));
        assert!(can_shrink_track_clearance(Nm::from_um(100), bc, bw, bc));
        // Pure tight clearance (400, 100): never expands, shrinks.
        assert!(!can_expand_track_clearance(bw, Nm::from_um(100), bw, bc));
        assert!(!can_expand_any_clearance(bw, Nm::from_um(100), bw, bc));
        assert!(can_shrink_track_clearance(bw, Nm::from_um(100), bw, bc));
        // Wide + tight clearance (600, 100): expands (300+300>500) AND shrinks (300+100<500).
        assert!(can_expand_track_clearance(
            Nm::from_um(600),
            Nm::from_um(100),
            bw,
            bc
        ));
        assert!(can_shrink_track_clearance(
            Nm::from_um(600),
            Nm::from_um(100),
            bw,
            bc
        ));

        // 2. Direct unit test for `for_each_sorted_diff`:
        let mut out = Vec::new();
        for_each_sorted_diff(&[1, 3, 5, 7, 9], &[0, 3, 4, 7, 10], |x| out.push(x));
        assert_eq!(out, vec![1, 5, 9]);

        // 3. Non-empty additive and subtractive discrete lattice scans increment
        //    `total_annular_lattice_scans` (kills `+= -> *=` on both add and sub scan counters),
        //    and single-buffer non-empty sub candidates (`v`, `slash`, `bslash`) each trigger
        //    `total_sub_core_scans` (kills `|| -> &&` and `delete !` on `has_sub_cand`).
        let mut b = Board::builder("scan_counts", Rect::from_mm(0.0, 0.0, 8.0, 8.0))
            .layers(2)
            .rules(DesignRules {
                trace_width: Nm::from_um(400),
                min_trace_width: Some(Nm::from_um(100)),
                clearance: Nm::from_um(300),
                min_clearance: Some(Nm::from_um(100)),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                ..Default::default()
            });
        let n_def = b.add_net("DEF");
        let n_wide = b.add_net_with_rules("WIDE", Some(Nm::from_um(900)), None);
        let n_tight = b.add_net_with_rules("TIGHT", Some(Nm::from_um(100)), Some(Nm::from_um(100)));
        let n_tight_only = b.add_net_with_rules("TIGHT_V", None, Some(Nm::from_um(100)));
        let n_wide_tight =
            b.add_net_with_rules("WIDE_TIGHT", Some(Nm::from_um(800)), Some(Nm::from_um(100)));
        let board = b.build();
        let cfg = GridConfig {
            pitch: Nm::from_um(250),
            ..Default::default()
        };
        let mut eng = GridEngine::new(&board, &cfg).unwrap();
        let r_def = eng.rule_index_for_net(n_def);
        let r_wide = eng.rule_index_for_net(n_wide);
        let r_tight = eng.rule_index_for_net(n_tight);
        let r_tight_only = eng.rule_index_for_net(n_tight_only);
        let r_wide_tight = eng.rule_index_for_net(n_wide_tight);

        let r_track = NetRoute {
            net_id: n_def,
            rule_idx: r_def,
            paths: Vec::new(),
            track_cells: vec![eng.idx(12, 12, 0)],
            diag_slash_cells: Vec::new(),
            diag_bslash_cells: Vec::new(),
            vias: Vec::new(),
            stub_segments: Vec::new(),
            stub_check_cells: Vec::new(),
            necked_stub_checks: Vec::new(),
            seeded_vias: Vec::new(),
            seeded_geometry: None,
        };
        eng.stamp_net(&r_track, 1);
        let routes = vec![Some(r_track.clone()), None];
        eng.apply_annular_net_deltas(&routes, 1, r_wide);
        assert_eq!(eng.total_annular_lattice_scans, 1);
        eng.rollback_annular_net_deltas();

        eng.apply_annular_net_deltas(&routes, 1, r_tight);
        assert_eq!(eng.total_annular_lattice_scans, 2);
        assert_eq!(eng.total_sub_core_scans, 1);
        eng.rollback_annular_net_deltas();
        eng.stamp_net(&r_track, -1);

        // Mixed-quadrant via-only shrink (`TIGHT_V` vs `WIDE_TIGHT`): track radius delta is 0
        // (700um == 700um) while via radius shrinks (600um < 800um), so `stamped_v` is non-empty
        // while `stamped_t`, `stamped_slash`, and `stamped_bslash` are all EMPTY!
        // Kills `|| -> &&` on `has_sub_cand` (`!stamped_bslash.is_empty()`).
        let r_via_tight = NetRoute {
            net_id: n_tight_only,
            rule_idx: r_tight_only,
            paths: Vec::new(),
            track_cells: vec![eng.idx(12, 12, 0)],
            diag_slash_cells: Vec::new(),
            diag_bslash_cells: Vec::new(),
            vias: Vec::new(),
            stub_segments: Vec::new(),
            stub_check_cells: Vec::new(),
            necked_stub_checks: Vec::new(),
            seeded_vias: Vec::new(),
            seeded_geometry: None,
        };
        eng.stamp_net(&r_via_tight, 1);
        let routes_v = vec![Some(r_via_tight.clone()), None];
        let before_core = eng.total_sub_core_scans;
        eng.apply_annular_net_deltas(&routes_v, 1, r_wide_tight);
        assert!(eng.stamped_t.is_empty());
        assert!(eng.stamped_slash.is_empty());
        assert!(eng.stamped_bslash.is_empty());
        assert!(!eng.stamped_v.is_empty());
        assert!(eng.total_sub_core_scans > before_core);
        eng.rollback_annular_net_deltas();
        eng.stamp_net(&r_via_tight, -1);
    }

    #[test]
    fn static_track_via_diag_and_segment_margin_with_npth_oval_slot_and_custom_rules() {
        use pcb_core::{DrillShape, KeepoutRestrictions, LayerSet, PadShape, Polygon};

        let rect_poly = |x0: i64, y0: i64, x1: i64, y1: i64| {
            Polygon::new(vec![
                Point::nm(x0, y0),
                Point::nm(x1, y0),
                Point::nm(x1, y1),
                Point::nm(x0, y1),
            ])
        };

        // 1. Rectangular board with an NPTH oval slot + keepouts + THT pads + SMD pad.
        let mut b =
            Board::builder("static_custom_via", Rect::from_mm(0.0, 0.0, 12.0, 12.0)).layers(2);
        let n1 = b.add_net("N1");
        // NPTH oval slot centered at (6.0, 6.0), width=1.0mm, height=0.4mm (y in [5.8, 6.2]).
        b.add_pad(
            "NPTH_SLOT",
            Point::mm(6.0, 6.0),
            PadShape::Oval {
                width: Nm::from_mm(1.0),
                height: Nm::from_mm(0.4),
            },
            0,
            LayerSet::All,
            None,
            Some(DrillShape::Oval {
                width: Nm::from_mm(1.0),
                height: Nm::from_mm(0.4),
            }),
        );
        // Via keepouts for exact half_v = 500_000 nm checks around (2.5, 3.0), (2.5, 8.0), (2.5, 5.5).
        let via_ko = KeepoutRestrictions {
            tracks: false,
            vias: true,
            copper_pours: false,
        };
        let mm = |v: f64| Nm::from_mm(v).0;
        // Horizontal distance = 499_999 nm (< 500_000, > 500_000 - 2).
        b.add_keepout_with_restrictions(
            "KO_X",
            Rect::new(
                Point::nm(mm(2.5) + 499_999, mm(2.5)),
                Point::nm(mm(3.5), mm(3.5)),
            ),
            LayerSet::Single(LayerId(0)),
            via_ko,
        );
        // Vertical distance = 499_999 nm (< 500_000, > 500_000 - 2).
        b.add_keepout_with_restrictions(
            "KO_Y",
            Rect::new(
                Point::nm(mm(2.0), mm(8.0) + 499_999),
                Point::nm(mm(3.0), mm(9.0)),
            ),
            LayerSet::Single(LayerId(0)),
            via_ko,
        );
        // Exact distance = 500_000 nm (== half_v -> NOT blocked).
        b.add_keepout_with_restrictions(
            "KO_EXACT",
            Rect::new(
                Point::nm(mm(2.5) + 500_000, mm(5.0)),
                Point::nm(mm(3.5), mm(6.0)),
            ),
            LayerSet::Single(LayerId(0)),
            via_ko,
        );
        // THT pad 1 at (9.0, 3.0): drill diameter 0.5mm (r = 250_000 nm).
        b.add_pad(
            "THT1",
            Point::mm(9.0, 3.0),
            PadShape::Circle {
                diameter: Nm::from_mm(0.8),
            },
            0,
            LayerSet::All,
            Some(n1),
            Some(DrillShape::Circle(Nm::from_mm(0.5))),
        );
        // THT pad 2 at (9.0, 6.0): drill diameter 0.8mm (r = 400_000 nm).
        b.add_pad(
            "THT2",
            Point::mm(9.0, 6.0),
            PadShape::Circle {
                diameter: Nm::from_mm(1.0),
            },
            0,
            LayerSet::All,
            Some(n1),
            Some(DrillShape::Circle(Nm::from_mm(0.8))),
        );
        // SMD pad at (9.0, 9.0): diameter 0.5mm (r = 250_000 nm), via-in-pad disallowed.
        b.add_smd_circle_pad(
            "SMD1",
            Point::mm(9.0, 9.0),
            Nm::from_mm(0.5),
            LayerId(0),
            Some(n1),
        );

        let mut board = b.build();
        board.rules.edge_clearance = Nm::from_um(250);
        board.rules.trace_width = Nm::from_um(200);
        board.rules.via_diameter = Nm::from_um(600);
        board.rules.via_drill = Nm::from_um(300);

        let cfg = GridConfig::default(); // pitch = 0.25mm
        let eng = GridEngine::new(&board, &cfg).expect("engine");
        assert!(eng.has_npth_oval_slots);

        let base_v = board.rules.via_diameter;
        let base_vdr = board.rules.via_drill;

        // 1a. is_track_cell_statically_blocked near NPTH oval slot:
        // Cell (6.0, 6.75) has distance 0.55mm to slot (edge_base=0.35mm -> unblocked, active_w=0.8mm -> edge=0.65mm -> blocked).
        let (tx, ty) = eng.geom.snap_point(Point::mm(6.0, 6.75));
        let tidx = eng.idx(tx, ty, 0);
        assert!(!eng.is_track_cell_statically_blocked(tx, ty, 0, tidx, board.rules.trace_width));
        assert!(eng.is_track_cell_statically_blocked(tx, ty, 0, tidx, Nm::from_um(800)));

        // 1b. is_via_cell_statically_blocked near NPTH oval slot:
        // Cell (6.0, 7.0) has margin 0.80mm to slot (edge_base=0.55mm -> unblocked).
        let (vx, vy) = eng.geom.snap_point(Point::mm(6.0, 7.0));
        let vidx = eng.idx(vx, vy, 0);
        assert!(!eng.is_via_cell_statically_blocked(vx, vy, 0, vidx, base_v, base_vdr));
        // active_via_d = 1.2mm -> edge_v = 0.85mm > 0.80mm -> blocked.
        assert!(eng.is_via_cell_statically_blocked(vx, vy, 0, vidx, Nm::from_um(1200), base_vdr));
        // Exact boundary: active_via_d = 1.1mm -> edge_v = 0.80mm == margin -> NOT blocked.
        assert!(!eng.is_via_cell_statically_blocked(vx, vy, 0, vidx, Nm::from_um(1100), base_vdr));

        // 1c. active_via_d < base_v unblocks a cell blocked at base_v by board edge:
        // Cell (0.5, 6.0) has margin 0.50mm; base edge_v = 0.55mm (blocked); active_via_d = 0.4mm -> edge_v = 0.45mm (unblocked).
        let (ex, ey) = eng.geom.snap_point(Point::mm(0.5, 6.0));
        let eidx = eng.idx(ex, ey, 0);
        assert!(eng.is_via_cell_statically_blocked(ex, ey, 0, eidx, base_v, base_vdr));
        assert!(!eng.is_via_cell_statically_blocked(ex, ey, 0, eidx, Nm::from_um(400), base_vdr));

        // 1d. Via keepouts (x-extent, y-extent, exact boundary) with active_via_d = 1.0mm (half = 500_000 nm):
        let (kx1, ky1) = eng.geom.snap_point(Point::mm(2.5, 3.0));
        assert!(eng.is_via_cell_statically_blocked(
            kx1,
            ky1,
            0,
            eng.idx(kx1, ky1, 0),
            Nm::from_um(1000),
            base_vdr
        ));
        let (kx2, ky2) = eng.geom.snap_point(Point::mm(2.5, 8.0));
        assert!(eng.is_via_cell_statically_blocked(
            kx2,
            ky2,
            0,
            eng.idx(kx2, ky2, 0),
            Nm::from_um(1000),
            base_vdr
        ));
        let (kx3, ky3) = eng.geom.snap_point(Point::mm(2.5, 5.5));
        assert!(!eng.is_via_cell_statically_blocked(
            kx3,
            ky3,
            0,
            eng.idx(kx3, ky3, 0),
            Nm::from_um(1000),
            base_vdr
        ));

        // 1e. THT pad drill overlap with active_via_drill != base_vdr:
        // Cell (9.5, 3.0) is 500_000 nm from THT1 (drill r=250_000):
        // base_vdr=300um (r=150_000) -> sep=100_000 >= 1.0 (unblocked).
        let (dx1, dy1) = eng.geom.snap_point(Point::mm(9.5, 3.0));
        let didx1 = eng.idx(dx1, dy1, 0);
        assert!(!eng.is_via_cell_statically_blocked(dx1, dy1, 0, didx1, base_v, base_vdr));
        // active_via_drill = 500um (r=250_000) -> sep = 0.0 < 1.0 -> blocked!
        assert!(eng.is_via_cell_statically_blocked(dx1, dy1, 0, didx1, base_v, Nm::from_um(500)));
        // Exact boundary: active_via_drill = 499_998 nm (r=249_999) -> sep = 1.0 (NOT < 1.0) -> unblocked!
        assert!(!eng.is_via_cell_statically_blocked(dx1, dy1, 0, didx1, base_v, Nm(499_998)));
        // Shrink active_via_drill < base_vdr unblocks THT2 at (9.5, 6.0):
        let (dx2, dy2) = eng.geom.snap_point(Point::mm(9.5, 6.0));
        let didx2 = eng.idx(dx2, dy2, 0);
        assert!(eng.is_via_cell_statically_blocked(dx2, dy2, 0, didx2, base_v, base_vdr));
        assert!(!eng.is_via_cell_statically_blocked(dx2, dy2, 0, didx2, base_v, Nm::from_um(100)));

        // 1f. SMD pad via-in-pad disallow with active_via_d != base_v:
        // Cell (9.75, 9.0) has point_to_pad_distance = 500_000 nm from SMD1 (r=250_000).
        let (sx, sy) = eng.geom.snap_point(Point::mm(9.75, 9.0));
        let sidx = eng.idx(sx, sy, 0);
        assert!(!eng.is_via_cell_statically_blocked(sx, sy, 0, sidx, base_v, base_vdr));
        // active_via_d = 1.0mm (half_v = 500_000) -> d = 500_000 < 500_001 -> blocked!
        assert!(eng.is_via_cell_statically_blocked(sx, sy, 0, sidx, Nm::from_um(1000), base_vdr));
        // Exact boundary: active_via_d = 999_998 nm (half_v = 499_999) -> d = 500_000 NOT < 500_000 -> unblocked!
        assert!(!eng.is_via_cell_statically_blocked(sx, sy, 0, sidx, Nm(999_998), base_vdr));

        // 1g. is_segment_board_margin_at_least with NPTH oval slot + non-NPTH THT pad:
        // Segment at y = 6.45mm passes 0.25mm from slot edge (y=6.2mm), min_margin = 0.30mm -> false.
        assert!(!eng.is_segment_board_margin_at_least(
            Segment::new(Point::mm(3.0, 6.45), Point::mm(9.0, 6.45)),
            300_000.0
        ));
        // Exact boundary: y = 6.50mm -> distance = 0.30mm == min_margin -> true.
        assert!(eng.is_segment_board_margin_at_least(
            Segment::new(Point::mm(3.0, 6.50), Point::mm(9.0, 6.50)),
            300_000.0
        ));
        // Passes within 0.15mm of circular THT1 drill at (9.0, 3.0) (NOT an NPTH oval slot) -> true.
        assert!(eng.is_segment_board_margin_at_least(
            Segment::new(Point::mm(7.0, 3.40), Point::mm(11.0, 3.40)),
            300_000.0
        ));

        // 2. is_diag_statically_blocked with cutout-only board (no non-rect outline, no NPTH slots).
        let mut bc = Board::builder("diag_cutout", Rect::from_mm(0.0, 0.0, 10.0, 10.0)).layers(2);
        bc.add_cutout(rect_poly(mm(4.0), mm(4.0), mm(6.0), mm(6.0)));
        let mut board_c = bc.build();
        board_c.rules.edge_clearance = Nm::from_um(250);
        board_c.rules.trace_width = Nm::from_um(200);
        let cfg_c = GridConfig {
            pitch: Nm::from_um(500),
            ..Default::default()
        };
        let eng_c = GridEngine::new(&board_c, &cfg_c).expect("engine_c");
        // Square (7, 7) spans [3.5..4.0, 3.5..4.0]; backslash diagonal (4.0, 3.5)-(3.5, 4.0)
        // has distance sqrt(0.25^2 + 0.25^2) = 353_553 nm from cutout corner (4.0, 4.0).
        // Base edge_t = 250 + 100 = 350um (< 353.55um -> unblocked); active_w = 400um -> edge_t = 450um (> 353.55um -> blocked).
        let sq = eng_c.idx(7, 7, 0);
        assert!(!eng_c.is_diag_statically_blocked(7, 7, 0, sq, false, Nm::from_um(200)));
        assert!(eng_c.is_diag_statically_blocked(7, 7, 0, sq, false, Nm::from_um(400)));
    }

    #[test]
    fn necked_stub_conflicts_with_routes_respects_min_hole_clearance() {
        let mut b =
            Board::builder("necked_stub_hole_clr", Rect::from_mm(0.0, 0.0, 10.0, 10.0)).layers(2);
        let n1 = b.add_net("N1");
        let n2 = b.add_net("N2");
        let mut board = b.build();
        board.rules.clearance = Nm::from_um(150);
        board.rules.trace_width = Nm::from_um(200);
        board.rules.via_diameter = Nm::from_um(600);
        board.rules.via_drill = Nm::from_um(300);
        board.rules.min_hole_clearance = Some(Nm::from_um(600));

        let cfg = GridConfig::default(); // pitch = 0.25mm
        let eng = GridEngine::new(&board, &cfg).expect("engine");
        let (vx, vy) = eng.geom.snap_point(Point::mm(5.0, 5.0));

        let other = NetRoute {
            net_id: n2,
            rule_idx: 0,
            paths: Vec::new(),
            track_cells: Vec::new(),
            diag_slash_cells: Vec::new(),
            diag_bslash_cells: Vec::new(),
            vias: vec![(vx, vy, 0, 1)],
            stub_segments: Vec::new(),
            stub_check_cells: Vec::new(),
            necked_stub_checks: Vec::new(),
            seeded_vias: Vec::new(),
            seeded_geometry: None,
        };
        let routes = vec![None, Some(other)];

        // stub_half=100um, other_via_half=300um, eff_clr=150um => cu_req = 550um.
        // other_via_drill_half=150um, min_hole_clr=600um => hole_req = 100 + 150 + 600 = 850um.
        let stub_conflict = StubSegment {
            seg: Segment::new(Point::mm(4.0, 5.80), Point::mm(6.0, 5.80)),
            layer: 0,
            width: Nm::from_um(200),
        };
        assert!(eng.necked_stub_conflicts_with_routes(n1, &stub_conflict, &routes, 0));

        let stub_clear = StubSegment {
            seg: Segment::new(Point::mm(4.0, 5.90), Point::mm(6.0, 5.90)),
            layer: 0,
            width: Nm::from_um(200),
        };
        assert!(!eng.necked_stub_conflicts_with_routes(n1, &stub_clear, &routes, 0));
    }
}
