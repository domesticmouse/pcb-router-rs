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
    Track, Via, case3_layer_prefer_horiz, resolve_layer_index,
};

use crate::GridConfig;
use crate::astar::HeapItem;
use crate::obstacles::PadObstacleGrid;
use crate::pour_penalties::{AntipadWebGrid, PourPenaltyGrid};
use crate::seed::FixedCopperObstacles;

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
    /// Per-layer preferred horizontal-routing direction (`true` = H, `false` = V; ADR-0011).
    pub(crate) layer_prefer_horiz: [bool; 256],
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
        let power_ortho = cfg.power_layer_track_cost;
        let power_diag = if cfg.ortho_cost > 0 {
            ((u64::from(power_ortho) * u64::from(cfg.diag_cost)) / u64::from(cfg.ortho_cost))
                .min(u64::from(u32::MAX)) as u32
        } else {
            power_ortho
        };
        for l in 0..nl {
            match board.layers[l as usize].role {
                LayerRole::Signal | LayerRole::Mixed => {}
                LayerRole::Jumper => {
                    layer_track_disallowed[l as usize] = true;
                }
                LayerRole::Power => {
                    if seed.allow_power_layer_tracks {
                        layer_power_penalty_ortho[l as usize] = power_ortho;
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

        let mut layer_prefer_horiz = [true; 256];
        if let Some(case3_horiz) = case3_layer_prefer_horiz(board) {
            for (l, &prefer_h) in case3_horiz.iter().enumerate().take(256) {
                layer_prefer_horiz[l] = prefer_h;
            }
        } else {
            for l in 0..nl {
                layer_prefer_horiz[l as usize] = l.is_multiple_of(2);
            }
        }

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
            layer_prefer_horiz,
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
            .expand(Nm(active_w.half_ceil().0.saturating_add(4)));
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
            .expand(Nm(active_w.half_ceil().0.saturating_add(4)));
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

#[cfg(test)]
mod tests;
