//! Optional EMI and return-path **Stitching Via** policies (ADR-0010).
//!
//! Executes strictly best-effort after baseline connectivity & large-island stitching
//! (ADR-0008/ADR-0009) and before the final `pcb-pour` pass in fixed descending
//! electrical-value order:
//! 1. **Return-Path Vias** near layer-transitioning signal **Through-Vias**
//! 2. Outer-perimeter **Via Fence** (optionally including interior cutouts)
//! 3. Periodic stitching grid (`GridPattern::Staggered` default, `Orthogonal` optional)
//!
//! Every candidate enforces exact DRC legality (with optional `extra_clearance_nm`),
//! same-net via/THT deduplication, multi-layer same-net pour coverage, and a hard
//! `foreign_zone.min_thickness` **Anti-Pad** web check on foreign `LayerRole::Power`
//! layers.

use std::cmp::Reverse;
use std::collections::{HashMap, HashSet};
use std::f64::consts::PI;
use std::ops::ControlFlow;

use i_overlay::i_shape::int::shape::{IntContour, IntShapes};
use pcb_core::distance::{
    point_to_board_margin_nm, point_to_keepout_distance_nm, point_to_pad_distance_nm,
    point_to_segment_distance_nm,
};
use pcb_core::spatial::IndexedFilledPolygon;
use pcb_core::{
    Board, FilledZoneKind, LayerId, LayerRole, NetId, Nm, Point, Rect, Track, Via,
};

use crate::config::{
    DEFAULT_VIA_FENCE_EXTRA_INSET_NM, EmiStitchingConfig, GridPattern, ReturnPathStitchConfig,
    StitchGridConfig, ViaFenceConfig,
};
use crate::geom::{
    CIRCLE_SIDES, circumscribed_radius, offset_shapes_inward_conservative,
    offset_shapes_outward_conservative, polygon_to_ccw_contour, rect_to_ccw_contour,
};
use crate::stitch::make_through_via;
use crate::{PourError, PourResult};

/// Extra safety margin (in nm) added to exact DRC checks so floating-point rounding never
/// produces a hairline violation.
const LEGAL_SAFETY_EPS_NM: f64 = 16.0;

/// Contact epsilon (in nm) for checking whether a track connects to a signal **Through-Via**.
const TRACK_VIA_CONTACT_EPS_NM: f64 = 16.0;

/// Radial ring step (in nm) used when searching for the closest legal **Return-Path Via** site.
const RETURN_PATH_RING_STEP_NM: i64 = 100_000;

/// Angular samples per concentric ring during **Return-Path Via** placement.
const RETURN_PATH_ANGLE_SAMPLES: usize = 32;

/// Number of bounded slide steps in each direction (`±spacing / 4`) along a **Via Fence** contour.
const FENCE_SLIDE_STEPS: usize = 8;

/// Outcome of running optional EMI and return-path stitching passes.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub(crate) struct EmiStitchOutcome {
    /// **Return-Path Vias** placed in Pass 1.
    pub(crate) return_path_vias: usize,
    /// **Via Fence** vias placed in Pass 2.
    pub(crate) fence_vias: usize,
    /// Periodic stitching grid vias placed in Pass 3.
    pub(crate) grid_vias: usize,
}

impl EmiStitchOutcome {
    /// Total EMI **Stitching Vias** placed across all enabled passes.
    pub(crate) const fn total_placed(&self) -> usize {
        self.return_path_vias + self.fence_vias + self.grid_vias
    }
}

/// Run all enabled optional EMI stitching passes in fixed ADR-0010 order:
/// (1) **Return-Path Vias** → (2) **Via Fence** → (3) Periodic stitching grid.
///
/// Newly placed full-stackup **Through-Vias** are appended directly to `vias`.
pub(crate) fn run_emi_stitching(
    board: &Board,
    pour: &PourResult,
    tracks: &[Track],
    vias: &mut Vec<Via>,
    config: &EmiStitchingConfig,
) -> Result<EmiStitchOutcome, PourError> {
    if !config.is_enabled() || board.layers.len() < 2 {
        return Ok(EmiStitchOutcome::default());
    }
    if config.max_vias == Some(0) {
        return Ok(EmiStitchOutcome::default());
    }

    let target_nets = resolve_target_nets(board, pour, config);
    if target_nets.is_empty() {
        return Ok(EmiStitchOutcome::default());
    }

    let pour_index = NetPourIndex::build(board, pour, &target_nets);
    let power_web_index = ForeignPowerZoneIndex::build(board, pour);
    let ctx = EmiContext {
        board,
        tracks,
        target_nets: &target_nets,
        pour_index: &pour_index,
        power_web_index: &power_web_index,
        config,
    };
    let mut newly_placed: Vec<Via> = Vec::new();
    let mut outcome = EmiStitchOutcome::default();

    // Pass 1: Return-Path Vias
    if let Some(ref rp_cfg) = config.return_path {
        let placed = run_return_path_pass(
            &ctx,
            rp_cfg,
            vias,
            &mut newly_placed,
            outcome.total_placed(),
        );
        outcome.return_path_vias = placed;
    }

    // Pass 2: Outer-perimeter Via Fence (optionally including cutouts)
    if let Some(ref fence_cfg) = config.edge_fence
        && !budget_exhausted(outcome.total_placed(), config.max_vias)
    {
        let placed = run_via_fence_pass(
            &ctx,
            fence_cfg,
            vias,
            &mut newly_placed,
            outcome.total_placed(),
        )?;
        outcome.fence_vias = placed;
    }

    // Pass 3: Periodic stitching grid
    if let Some(ref grid_cfg) = config.grid
        && !budget_exhausted(outcome.total_placed(), config.max_vias)
    {
        let placed = run_stitch_grid_pass(
            &ctx,
            grid_cfg,
            vias,
            &mut newly_placed,
            outcome.total_placed(),
        );
        outcome.grid_vias = placed;
    }

    Ok(outcome)
}

/// Shared read-only context for the three sequential EMI stitching passes.
struct EmiContext<'a> {
    board: &'a Board,
    tracks: &'a [Track],
    target_nets: &'a [NetId],
    pour_index: &'a NetPourIndex<'a>,
    power_web_index: &'a ForeignPowerZoneIndex<'a>,
    config: &'a EmiStitchingConfig,
}

#[inline]
fn budget_exhausted(placed: usize, cap: Option<usize>) -> bool {
    cap.is_some_and(|limit| placed >= limit)
}

/// Resolve eligible target nets for EMI stitching:
/// - Default (`target_nets: None`): every net with poured **Filled Copper Zones** on `>= 2`
///   distinct valid copper layers.
/// - Allowlist (`target_nets: Some(names)`): intersection of allowlisted net names with the
///   `>= 2` distinct poured-layer nets.
///
/// Returned in deterministic `(Reverse(max_zone_priority), net_id)` order.
fn resolve_target_nets(
    board: &Board,
    pour: &PourResult,
    config: &EmiStitchingConfig,
) -> Vec<NetId> {
    let valid_layers: HashSet<LayerId> = board.layers.iter().map(|l| l.id).collect();
    let mut layers_by_net: HashMap<NetId, HashSet<LayerId>> = HashMap::new();

    for zone in &pour.zones {
        if zone.kind != FilledZoneKind::Pour || !valid_layers.contains(&zone.layer) {
            continue;
        }
        if zone.polygons.iter().any(|p| p.is_valid()) {
            layers_by_net.entry(zone.net).or_default().insert(zone.layer);
        }
    }

    let allowlist: Option<HashSet<&str>> = config
        .target_nets
        .as_ref()
        .map(|names| names.iter().map(String::as_str).collect());

    let mut max_prio: HashMap<NetId, u32> = HashMap::new();
    for z in &board.zones {
        max_prio
            .entry(z.net)
            .and_modify(|p| *p = (*p).max(z.priority))
            .or_insert(z.priority);
    }

    let mut eligible: Vec<NetId> = layers_by_net
        .into_iter()
        .filter(|(_, layers)| layers.len() >= 2)
        .map(|(net, _)| net)
        .filter(|&net_id| {
            let Some(ref allowed) = allowlist else {
                return true;
            };
            board
                .nets
                .iter()
                .find(|n| n.id == net_id)
                .is_some_and(|net| allowed.contains(net.name.as_str()))
        })
        .collect();

    eligible.sort_by_key(|&net_id| (Reverse(max_prio.get(&net_id).copied().unwrap_or(0)), net_id));
    eligible
}

/// Indexed poured **Filled Copper Zones** per target net and layer for fast containment
/// and neighborhood queries.
struct NetPourIndex<'a> {
    /// `by_net[net_id]` maps `LayerId` -> indexed polygons + bounding boxes on that layer.
    by_net: HashMap<NetId, HashMap<LayerId, Vec<(IndexedFilledPolygon<'a>, Rect)>>>,
}

impl<'a> NetPourIndex<'a> {
    fn build(board: &Board, pour: &'a PourResult, target_nets: &[NetId]) -> Self {
        let valid_layers: HashSet<LayerId> = board.layers.iter().map(|l| l.id).collect();
        let target_set: HashSet<NetId> = target_nets.iter().copied().collect();
        let mut by_net: HashMap<NetId, HashMap<LayerId, Vec<(IndexedFilledPolygon<'a>, Rect)>>> =
            HashMap::new();

        for zone in &pour.zones {
            if zone.kind != FilledZoneKind::Pour
                || !valid_layers.contains(&zone.layer)
                || !target_set.contains(&zone.net)
            {
                continue;
            }
            for poly in &zone.polygons {
                if !poly.is_valid() {
                    continue;
                }
                let ipoly = IndexedFilledPolygon::new(poly);
                if let Some(bb) = ipoly.bbox() {
                    by_net
                        .entry(zone.net)
                        .or_default()
                        .entry(zone.layer)
                        .or_default()
                        .push((ipoly, bb));
                }
            }
        }

        Self { by_net }
    }

    /// Returns `true` if `net_id` has a poured polygon on `layer` containing `pt`.
    fn contains_on_layer(&self, net_id: NetId, layer: LayerId, pt: Point) -> bool {
        let Some(layers) = self.by_net.get(&net_id) else {
            return false;
        };
        let Some(polys) = layers.get(&layer) else {
            return false;
        };
        polys
            .iter()
            .any(|(ipoly, bb)| bb.contains_point(pt) && ipoly.contains_point(pt))
    }

    /// Returns the number of distinct layers on which `net_id` has a poured polygon
    /// containing `pt`.
    fn covered_layer_count(&self, net_id: NetId, pt: Point) -> usize {
        let Some(layers) = self.by_net.get(&net_id) else {
            return 0;
        };
        let mut count = 0usize;
        for polys in layers.values() {
            if polys
                .iter()
                .any(|(ipoly, bb)| bb.contains_point(pt) && ipoly.contains_point(pt))
            {
                count += 1;
            }
        }
        count
    }

    /// Returns `true` if `net_id` has any poured polygon on `layer` whose bounding box
    /// inflated by `margin_nm` contains `pt`.
    fn has_pour_near_on_layer(
        &self,
        net_id: NetId,
        layer: LayerId,
        pt: Point,
        margin_nm: i64,
    ) -> bool {
        let Some(layers) = self.by_net.get(&net_id) else {
            return false;
        };
        let Some(polys) = layers.get(&layer) else {
            return false;
        };
        let m = Nm(margin_nm.max(0));
        polys.iter().any(|(_, bb)| bb.expand(m).contains_point(pt))
    }
}

/// Pre-indexed **Filled Copper Zones** on `LayerRole::Power` layers for enforcing the hard
/// `foreign_zone.min_thickness` **Anti-Pad** web check (ADR-0010).
struct PowerZoneRecord<'a> {
    layer: LayerId,
    net: NetId,
    clearance_nm: i64,
    min_thickness_nm: i64,
    polys: Vec<(IndexedFilledPolygon<'a>, Rect)>,
}

struct ForeignPowerZoneIndex<'a> {
    zones: Vec<PowerZoneRecord<'a>>,
}

impl<'a> ForeignPowerZoneIndex<'a> {
    fn build(board: &Board, pour: &'a PourResult) -> Self {
        let power_layers: HashSet<LayerId> = board
            .layers
            .iter()
            .filter(|l| l.role == LayerRole::Power)
            .map(|l| l.id)
            .collect();

        if power_layers.is_empty() {
            return Self { zones: Vec::new() };
        }

        // Resolve conservative `(max clearance, max min_thickness)` per `(layer, net)` from
        // declared ZoneOutlines on `LayerRole::Power` layers.
        let mut rules_by_layer_net: HashMap<(LayerId, NetId), (i64, i64)> = HashMap::new();
        for z in &board.zones {
            if !power_layers.contains(&z.layer) {
                continue;
            }
            rules_by_layer_net
                .entry((z.layer, z.net))
                .and_modify(|(clr, min_t)| {
                    *clr = (*clr).max(z.clearance.0.max(0));
                    *min_t = (*min_t).max(z.min_thickness.0.max(0));
                })
                .or_insert((z.clearance.0.max(0), z.min_thickness.0.max(0)));
        }

        let mut zones = Vec::new();
        for fz in &pour.zones {
            if fz.kind != FilledZoneKind::Pour || !power_layers.contains(&fz.layer) {
                continue;
            }
            let (clr, min_t) = rules_by_layer_net
                .get(&(fz.layer, fz.net))
                .copied()
                .unwrap_or_else(|| {
                    (
                        fz.clearance.map_or(board.rules.clearance.0, |c| c.0).max(0),
                        board.rules.effective_min_trace_width().0.max(0),
                    )
                });
            let mut polys = Vec::new();
            for poly in &fz.polygons {
                if !poly.is_valid() {
                    continue;
                }
                let ipoly = IndexedFilledPolygon::new(poly);
                if let Some(bb) = ipoly.bbox() {
                    polys.push((ipoly, bb));
                }
            }
            if !polys.is_empty() {
                zones.push(PowerZoneRecord {
                    layer: fz.layer,
                    net: fz.net,
                    clearance_nm: clr,
                    min_thickness_nm: min_t,
                    polys,
                });
            }
        }

        Self { zones }
    }

    /// Hard ADR-0010 Anti-Pad web check: returns `true` iff placing a full-stackup
    /// **Through-Via** of `cand_net` at `pos` does NOT leave less than
    /// `foreign_zone.min_thickness` of copper web against any existing foreign **Anti-Pad**,
    /// boundary, or earlier newly-placed EMI via **Anti-Pad** on any foreign
    /// `LayerRole::Power` zone.
    fn is_safe(
        &self,
        board: &Board,
        cand_net: NetId,
        pos: Point,
        newly_placed_emi_vias: &[Via],
    ) -> bool {
        if self.zones.is_empty() {
            return true;
        }

        let cand_copper_r = (board.rules.via_diameter.max(board.rules.via_drill).0 + 1) / 2;

        for pz in &self.zones {
            if pz.net == cand_net {
                continue;
            }

            let eff_clr = board
                .effective_clearance(Some(pz.net), Some(cand_net))
                .0
                .max(pz.clearance_nm);
            // Match filler.rs's outward-conservative circumscribed Anti-Pad radius.
            let cand_antipad_r_nm = circumscribed_radius(cand_copper_r.saturating_add(eff_clr), CIRCLE_SIDES);
            let cand_antipad_r = cand_antipad_r_nm as f64;
            let min_web = pz.min_thickness_nm as f64;
            let check_radius_nm = cand_antipad_r_nm
                .saturating_add(pz.min_thickness_nm)
                .saturating_add(LEGAL_SAFETY_EPS_NM.ceil() as i64);
            let check_radius_f = cand_antipad_r + min_web + LEGAL_SAFETY_EPS_NM;

            let mut interacts_with_zone = false;

            for (ipoly, bb) in &pz.polys {
                if !bb.expand(Nm(check_radius_nm)).contains_point(pos) {
                    continue;
                }

                let inside = ipoly.contains_point(pos);
                let query = Rect::new(
                    Point::nm(
                        pos.x.0.saturating_sub(check_radius_nm),
                        pos.y.0.saturating_sub(check_radius_nm),
                    ),
                    Point::nm(
                        pos.x.0.saturating_add(check_radius_nm),
                        pos.y.0.saturating_add(check_radius_nm),
                    ),
                );

                let mut min_edge_dist = f64::INFINITY;
                let threshold = if inside {
                    check_radius_f
                } else {
                    cand_antipad_r + LEGAL_SAFETY_EPS_NM
                };

                let _ = ipoly.query_all_edges_while(query, |edge| {
                    let d = point_to_segment_distance_nm(pos, edge);
                    if d < min_edge_dist {
                        min_edge_dist = d;
                    }
                    if min_edge_dist < threshold {
                        ControlFlow::Break(())
                    } else {
                        ControlFlow::Continue(())
                    }
                });

                if inside {
                    // Inside the foreign power plane: require full `cand_antipad_r + min_thickness`
                    // clearance to every boundary and every existing Anti-Pad hole.
                    if min_edge_dist < check_radius_f {
                        return false;
                    }
                    interacts_with_zone = true;
                } else if min_edge_dist < cand_antipad_r + LEGAL_SAFETY_EPS_NM {
                    // Outside the polygon (or inside an existing Anti-Pad hole), but the new
                    // Anti-Pad would bite into the foreign power plane boundary/hole and merge
                    // or notch it.
                    return false;
                }
            }

            // Also enforce the `min_thickness` web check against every earlier newly-placed
            // EMI via (which has not yet been punched into `pour.zones`).
            if interacts_with_zone {
                for other in newly_placed_emi_vias {
                    if other.net == pz.net || !other.spans_layer(pz.layer) {
                        continue;
                    }
                    let other_copper_r = (other.diameter.max(other.drill).0 + 1) / 2;
                    let other_clr = board
                        .effective_clearance(Some(pz.net), Some(other.net))
                        .0
                        .max(pz.clearance_nm);
                    let other_antipad_r = circumscribed_radius(
                        other_copper_r.saturating_add(other_clr),
                        CIRCLE_SIDES,
                    ) as f64;
                    let req_dist = cand_antipad_r + other_antipad_r + min_web + LEGAL_SAFETY_EPS_NM;
                    if pos.distance_nm(other.position) < req_dist {
                        return false;
                    }
                }
            }
        }

        true
    }
}

/// Exact DRC-matching legality check for placing an optional EMI **Through-Via** of `net_id`
/// at `pos`, applying `extra_clearance_nm` on top of DRC clearances (ADR-0010).
fn is_emi_via_legal(
    board: &Board,
    net_id: NetId,
    pos: Point,
    tracks: &[Track],
    vias: &[Via],
    extra_clearance_nm: i64,
) -> bool {
    let via_r = board.rules.via_diameter.half_f64();
    let drill_r = board.rules.via_drill.half_f64();
    let copper_r = via_r.max(drill_r);
    let extra = extra_clearance_nm.max(0) as f64;

    // 1. Board edge & interior cutouts margin (`max(min_edge_clearance, extra_clearance) + copper_r`).
    let edge_clr = board.rules.edge_clearance.0.max(0).max(extra_clearance_nm.max(0)) as f64;
    let edge_req = edge_clr + copper_r + LEGAL_SAFETY_EPS_NM;
    if point_to_board_margin_nm(pos, board) < edge_req {
        return false;
    }

    // 2. Via keepouts on any spanned layer (Through-Via spans all layers).
    for ko in &board.keepouts {
        if !ko.restrictions.vias {
            continue;
        }
        if point_to_keepout_distance_nm(pos, ko) < copper_r + extra + LEGAL_SAFETY_EPS_NM {
            return false;
        }
    }

    // 3. Pads (foreign clearances + extra, NPTH drills, same-net THT drill overlap, via-in-pad).
    for pad in &board.pads {
        if pad.net == Some(net_id) {
            if let Some(drill) = pad.drill {
                let min_drill_dist = drill_r + drill.half_f64() + LEGAL_SAFETY_EPS_NM;
                if pos.distance_nm(pad.position) < min_drill_dist {
                    return false;
                }
            } else if !board.rules.allow_via_in_pad
                && point_to_pad_distance_nm(pos, pad) < copper_r + LEGAL_SAFETY_EPS_NM
            {
                return false;
            }
        } else {
            let clr = board.effective_clearance(Some(net_id), pad.net).0 as f64 + extra;
            if point_to_pad_distance_nm(pos, pad) < copper_r + clr + LEGAL_SAFETY_EPS_NM {
                return false;
            }
            if let Some(drill) = pad.drill {
                let min_d = drill.half_f64() + copper_r + clr + LEGAL_SAFETY_EPS_NM;
                if pos.distance_nm(pad.position) < min_d {
                    return false;
                }
            }
        }
    }

    // 4. Foreign tracks on any layer.
    for track in tracks {
        if track.net == net_id {
            continue;
        }
        let clr = board
            .effective_clearance(Some(net_id), Some(track.net))
            .0 as f64
            + extra;
        let req = copper_r + track.width.half_f64() + clr + LEGAL_SAFETY_EPS_NM;
        if point_to_segment_distance_nm(pos, track.segment()) < req {
            return false;
        }
    }

    // 5. Existing vias (foreign clearance + extra; same-net drill overlap).
    for via in vias {
        let dist = pos.distance_nm(via.position);
        if via.net == net_id {
            let min_drill = drill_r + via.drill.half_f64() + LEGAL_SAFETY_EPS_NM;
            if dist < min_drill {
                return false;
            }
        } else {
            let clr = board
                .effective_clearance(Some(net_id), Some(via.net))
                .0 as f64
                + extra;
            let other_r = via.diameter.max(via.drill).half_f64();
            let req = copper_r + other_r + clr + LEGAL_SAFETY_EPS_NM;
            if dist < req {
                return false;
            }
        }
    }

    true
}

/// Returns `true` if any existing same-net (`net_id`) via or **Through-Hole Pad (THT)**
/// lies strictly within `dedup_radius_nm` **Centerline Distance** of `pos`.
fn has_same_net_via_or_tht_within(
    board: &Board,
    net_id: NetId,
    pos: Point,
    vias: &[Via],
    dedup_radius_nm: f64,
) -> bool {
    for via in vias {
        if via.net == net_id && pos.distance_nm(via.position) < dedup_radius_nm {
            return true;
        }
    }
    for pad in &board.pads {
        if pad.net == Some(net_id)
            && pad.drill.is_some()
            && pos.distance_nm(pad.position) < dedup_radius_nm
        {
            return true;
        }
    }
    false
}

// =============================================================================
// Pass 1: Return-Path Vias
// =============================================================================

/// Compute the adjacent reference pour layer(s) of `ref_net` for signal layer at stackup
/// index `sig_idx` near `pos` (within `search_margin_nm`).
fn adjacent_reference_layers(
    board: &Board,
    pour_index: &NetPourIndex<'_>,
    ref_net: NetId,
    sig_idx: usize,
    pos: Point,
    search_margin_nm: i64,
) -> Vec<LayerId> {
    let n = board.layers.len();
    let mut immediate = Vec::new();
    if sig_idx > 0 {
        let l = board.layers[sig_idx - 1].id;
        if pour_index.has_pour_near_on_layer(ref_net, l, pos, search_margin_nm) {
            immediate.push(l);
        }
    }
    if sig_idx + 1 < n {
        let l = board.layers[sig_idx + 1].id;
        if pour_index.has_pour_near_on_layer(ref_net, l, pos, search_margin_nm) {
            immediate.push(l);
        }
    }
    if !immediate.is_empty() {
        return immediate;
    }

    // Coplanar reference pour on the signal layer itself (e.g., B.Cu GND pour when In2.Cu
    // is a foreign power plane).
    let self_layer = board.layers[sig_idx].id;
    if pour_index.has_pour_near_on_layer(ref_net, self_layer, pos, search_margin_nm) {
        return vec![self_layer];
    }

    // Fallback: nearest stackup layer(s) carrying `ref_net` pour near `pos`.
    let mut best_dist = usize::MAX;
    let mut nearest = Vec::new();
    for (idx, layer) in board.layers.iter().enumerate() {
        if idx == sig_idx {
            continue;
        }
        if !pour_index.has_pour_near_on_layer(ref_net, layer.id, pos, search_margin_nm) {
            continue;
        }
        let d = idx.abs_diff(sig_idx);
        if d < best_dist {
            best_dist = d;
            nearest.clear();
            nearest.push(layer.id);
        } else if d == best_dist {
            nearest.push(layer.id);
        }
    }
    nearest
}

fn run_return_path_pass(
    ctx: &EmiContext<'_>,
    rp_cfg: &ReturnPathStitchConfig,
    vias: &mut Vec<Via>,
    newly_placed: &mut Vec<Via>,
    global_placed_before: usize,
) -> usize {
    let EmiContext {
        board,
        tracks,
        target_nets,
        pour_index,
        power_web_index,
        config: emi_cfg,
    } = *ctx;
    if rp_cfg.max_distance_nm <= 0 || rp_cfg.max_vias == Some(0) {
        return 0;
    }
    let (Some(top_layer), Some(bottom_layer)) = (board.top_layer(), board.bottom_layer()) else {
        return 0;
    };

    let layer_idx_map: HashMap<LayerId, usize> = board
        .layers
        .iter()
        .enumerate()
        .map(|(i, l)| (l.id, i))
        .collect();

    // Index tracks by net for fast lookup of tracks touching each signal Through-Via.
    let mut tracks_by_net: HashMap<NetId, Vec<&Track>> = HashMap::new();
    for tr in tracks {
        tracks_by_net.entry(tr.net).or_default().push(tr);
    }

    struct ReturnPathTask {
        sig_pos: Point,
        sig_net: NetId,
        sig_copper_r: i64,
        ref_net: NetId,
        ref_layers_a: Vec<LayerId>,
        ref_layers_b: Vec<LayerId>,
    }

    let mut tasks: Vec<ReturnPathTask> = Vec::new();
    let max_dist = rp_cfg.max_distance_nm;

    // Examine all baseline signal Through-Vias (before EMI vias are added).
    for via in vias.iter() {
        // Must be a full-stackup Through-Via.
        if via.start_layer != top_layer || via.end_layer != bottom_layer {
            continue;
        }
        let Some(net_tracks) = tracks_by_net.get(&via.net) else {
            continue;
        };

        let via_r = via.diameter.max(via.drill).half_f64();
        let mut connected_layers: Vec<LayerId> = Vec::new();
        for tr in net_tracks {
            let contact_r = via_r + tr.width.half_f64() + TRACK_VIA_CONTACT_EPS_NM;
            if point_to_segment_distance_nm(via.position, tr.segment()) <= contact_r
                && !connected_layers.contains(&tr.layer)
            {
                connected_layers.push(tr.layer);
            }
        }
        if connected_layers.len() < 2 {
            continue;
        }

        let sig_copper_r = (via.diameter.max(via.drill).0 + 1) / 2;

        for &ref_net in target_nets {
            if ref_net == via.net {
                continue;
            }
            // Check whether any pair of connected track layers references disjoint `ref_net`
            // pours/planes (ADR-0010 topological layer-transition filter).
            let mut found_pair: Option<(Vec<LayerId>, Vec<LayerId>)> = None;
            'pairs: for i in 0..connected_layers.len() {
                let Some(&idx_a) = layer_idx_map.get(&connected_layers[i]) else {
                    continue;
                };
                let refs_a =
                    adjacent_reference_layers(board, pour_index, ref_net, idx_a, via.position, max_dist);
                if refs_a.is_empty() {
                    continue;
                }
                for &layer_b in &connected_layers[(i + 1)..] {
                    let Some(&idx_b) = layer_idx_map.get(&layer_b) else {
                        continue;
                    };
                    let refs_b = adjacent_reference_layers(
                        board,
                        pour_index,
                        ref_net,
                        idx_b,
                        via.position,
                        max_dist,
                    );
                    if refs_b.is_empty() {
                        continue;
                    }
                    let disjoint = refs_a.iter().all(|la| !refs_b.contains(la));
                    if disjoint {
                        found_pair = Some((refs_a, refs_b));
                        break 'pairs;
                    }
                }
            }

            if let Some((ref_layers_a, ref_layers_b)) = found_pair {
                tasks.push(ReturnPathTask {
                    sig_pos: via.position,
                    sig_net: via.net,
                    sig_copper_r,
                    ref_net,
                    ref_layers_a,
                    ref_layers_b,
                });
            }
        }
    }

    // Deterministic `(x, y, net_id)` order (ADR-0010).
    tasks.sort_by_key(|t| (t.sig_pos.x, t.sig_pos.y, t.ref_net, t.sig_net));

    let cand_copper_r = (board.rules.via_diameter.max(board.rules.via_drill).0 + 1) / 2;
    let extra = emi_cfg.extra_clearance_nm.max(0);
    let max_dist_f = max_dist as f64;
    let mut placed = 0usize;

    for task in tasks {
        if budget_exhausted(placed, rp_cfg.max_vias)
            || budget_exhausted(global_placed_before + placed, emi_cfg.max_vias)
        {
            break;
        }

        // Greedy cluster sharing & deduplication: if any already-placed same-net Through-Via
        // or THT pad lies within `max_distance_nm` of this signal via, it is already satisfied.
        if has_same_net_via_or_tht_within(
            board,
            task.ref_net,
            task.sig_pos,
            vias,
            max_dist_f + 1.0,
        ) {
            continue;
        }

        let eff_clr = board
            .effective_clearance(Some(task.ref_net), Some(task.sig_net))
            .0
            .max(0);
        let r_min = cand_copper_r
            .saturating_add(task.sig_copper_r)
            .saturating_add(eff_clr)
            .saturating_add(extra)
            .saturating_add(LEGAL_SAFETY_EPS_NM.ceil() as i64)
            .max(1);

        if r_min > max_dist {
            continue;
        }

        // Concentric ring search from `r_min` to `max_dist` for the closest legal companion via.
        let mut best_pt: Option<(Point, f64)> = None;
        let mut r = r_min;
        loop {
            let rf = r as f64;
            for k in 0..RETURN_PATH_ANGLE_SAMPLES {
                let angle = (k as f64) * (2.0 * PI / RETURN_PATH_ANGLE_SAMPLES as f64);
                let pt = Point::nm(
                    task.sig_pos.x.0.saturating_add((rf * angle.cos()).round() as i64),
                    task.sig_pos.y.0.saturating_add((rf * angle.sin()).round() as i64),
                );
                let d = pt.distance_nm(task.sig_pos);
                if d > max_dist_f {
                    continue;
                }

                // Must stitch at least one layer from `ref_layers_a` and one from `ref_layers_b`.
                let touches_a = task
                    .ref_layers_a
                    .iter()
                    .any(|&l| pour_index.contains_on_layer(task.ref_net, l, pt));
                if !touches_a {
                    continue;
                }
                let touches_b = task
                    .ref_layers_b
                    .iter()
                    .any(|&l| pour_index.contains_on_layer(task.ref_net, l, pt));
                if !touches_b {
                    continue;
                }

                if !is_emi_via_legal(board, task.ref_net, pt, tracks, vias, extra) {
                    continue;
                }
                if !power_web_index.is_safe(board, task.ref_net, pt, newly_placed) {
                    continue;
                }

                let is_better = match best_pt {
                    None => true,
                    Some((bp, bd)) => {
                        d < bd - 1.0 || ((d - bd).abs() <= 1.0 && (pt.x, pt.y) < (bp.x, bp.y))
                    }
                };
                if is_better {
                    best_pt = Some((pt, d));
                }
            }

            if best_pt.is_some() || r >= max_dist {
                break;
            }
            r = r.saturating_add(RETURN_PATH_RING_STEP_NM).min(max_dist);
        }

        if let Some((pt, _)) = best_pt
            && let Some(via) = make_through_via(board, task.ref_net, pt)
        {
            vias.push(via.clone());
            newly_placed.push(via);
            placed += 1;
        }
    }

    placed
}

// =============================================================================
// Pass 2: Outer-Perimeter Via Fence
// =============================================================================

/// Normalize a closed contour's vertex rotation so its lexicographically smallest `(x, y)`
/// vertex is at index 0, ensuring deterministic arc-length sampling.
fn normalize_contour_start(contour: &IntContour<i64>) -> Vec<Point> {
    if contour.is_empty() {
        return Vec::new();
    }
    let mut best_idx = 0usize;
    for i in 1..contour.len() {
        if (contour[i].x, contour[i].y) < (contour[best_idx].x, contour[best_idx].y) {
            best_idx = i;
        }
    }
    let mut pts = Vec::with_capacity(contour.len());
    for i in 0..contour.len() {
        let p = contour[(best_idx + i) % contour.len()];
        pts.push(Point::nm(p.x, p.y));
    }
    pts
}

/// Precomputed arc-length parameterization of a closed polyline loop.
struct ClosedLoop {
    pts: Vec<Point>,
    cum_len: Vec<f64>,
    total_len: f64,
}

impl ClosedLoop {
    fn from_contour(contour: &IntContour<i64>) -> Option<Self> {
        let pts = normalize_contour_start(contour);
        if pts.len() < 3 {
            return None;
        }
        let mut cum_len = Vec::with_capacity(pts.len() + 1);
        cum_len.push(0.0);
        let mut total = 0.0;
        for i in 0..pts.len() {
            let a = pts[i];
            let b = pts[(i + 1) % pts.len()];
            total += a.distance_nm(b);
            cum_len.push(total);
        }
        if total < 1.0 {
            return None;
        }
        Some(Self {
            pts,
            cum_len,
            total_len: total,
        })
    }

    /// Sample the point at arc-length `s` (wrapped modulo `total_len`).
    fn sample(&self, s: f64) -> Point {
        let wrapped = s.rem_euclid(self.total_len);
        // Binary search for edge `i` with `cum_len[i] <= wrapped <= cum_len[i + 1]`.
        let mut lo = 0usize;
        let mut hi = self.pts.len();
        while lo + 1 < hi {
            let mid = (lo + hi) / 2;
            if self.cum_len[mid] <= wrapped {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        let a = self.pts[lo];
        let b = self.pts[(lo + 1) % self.pts.len()];
        let seg_start = self.cum_len[lo];
        let seg_len = (self.cum_len[lo + 1] - seg_start).max(1e-9);
        let t = ((wrapped - seg_start) / seg_len).clamp(0.0, 1.0);
        let x = a.x.0 as f64 + t * (b.x.0 - a.x.0) as f64;
        let y = a.y.0 as f64 + t * (b.y.0 - a.y.0) as f64;
        Point::nm(x.round() as i64, y.round() as i64)
    }
}

/// Compute the fence perimeter loops (outer `Edge.Cuts` inset inward, plus optionally
/// interior cutouts offset outward) at the clamped ADR-0010 inset.
fn build_fence_loops(
    board: &Board,
    emi_cfg: &EmiStitchingConfig,
    fence_cfg: &ViaFenceConfig,
) -> Result<Vec<ClosedLoop>, PourError> {
    let via_copper_r = (board.rules.via_diameter.max(board.rules.via_drill).0 + 1) / 2;
    let min_edge = board.rules.edge_clearance.0.max(0);
    let extra = emi_cfg.extra_clearance_nm.max(0);
    // Clamped legal minimum includes safety epsilon so rectangular outlines at exact
    // `legal_min_inset` pass `is_emi_via_legal` without rounding loss.
    let legal_min_inset = min_edge
        .max(extra)
        .saturating_add(via_copper_r)
        .saturating_add(LEGAL_SAFETY_EPS_NM.ceil() as i64 * 2);
    let default_inset = min_edge
        .max(extra)
        .saturating_add(via_copper_r)
        .saturating_add(DEFAULT_VIA_FENCE_EXTRA_INSET_NM);
    let inset = fence_cfg
        .perimeter_offset_nm
        .map_or(default_inset, |ov| ov.max(legal_min_inset));

    let mut loops = Vec::new();

    // Outer Edge.Cuts perimeter inset inward by `inset`.
    let outer_shapes: IntShapes<i64> = if let Some(ref poly) = board.outline_polygon {
        if let Some(c) = polygon_to_ccw_contour(poly) {
            offset_shapes_inward_conservative(&vec![vec![c]], inset)?
        } else {
            Vec::new()
        }
    } else {
        let shrunk = Rect {
            min: Point::nm(board.outline.min.x.0 + inset, board.outline.min.y.0 + inset),
            max: Point::nm(board.outline.max.x.0 - inset, board.outline.max.y.0 - inset),
        };
        match rect_to_ccw_contour(shrunk) {
            Some(c) => vec![vec![c]],
            None => Vec::new(),
        }
    };

    for shape in &outer_shapes {
        if let Some(outer_contour) = shape.first()
            && let Some(lp) = ClosedLoop::from_contour(outer_contour)
        {
            loops.push(lp);
        }
    }

    // Optional interior cutouts offset outward by `inset`.
    if fence_cfg.include_cutouts && !board.cutouts.is_empty() {
        let mut cutout_shapes: IntShapes<i64> = Vec::with_capacity(board.cutouts.len());
        for cutout in &board.cutouts {
            if let Some(c) = polygon_to_ccw_contour(cutout) {
                cutout_shapes.push(vec![c]);
            }
        }
        if !cutout_shapes.is_empty() {
            let expanded = offset_shapes_outward_conservative(&cutout_shapes, inset)?;
            for shape in &expanded {
                if let Some(outer_contour) = shape.first()
                    && let Some(lp) = ClosedLoop::from_contour(outer_contour)
                {
                    loops.push(lp);
                }
            }
        }
    }

    Ok(loops)
}

fn run_via_fence_pass(
    ctx: &EmiContext<'_>,
    fence_cfg: &ViaFenceConfig,
    vias: &mut Vec<Via>,
    newly_placed: &mut Vec<Via>,
    global_placed_before: usize,
) -> Result<usize, PourError> {
    let EmiContext {
        board,
        tracks,
        target_nets,
        pour_index,
        power_web_index,
        config: emi_cfg,
    } = *ctx;
    if fence_cfg.spacing_nm <= 0 || fence_cfg.max_vias == Some(0) {
        return Ok(0);
    }

    let loops = build_fence_loops(board, emi_cfg, fence_cfg)?;
    if loops.is_empty() {
        return Ok(0);
    }

    let spacing_f = fence_cfg.spacing_nm as f64;
    let dedup_r = spacing_f * 0.5;
    let max_slide = spacing_f * 0.25;
    let extra = emi_cfg.extra_clearance_nm.max(0);
    let mut placed = 0usize;

    // Precompute deterministic slide offsets: `0, +step, -step, +2*step, -2*step, ...`
    let mut slide_deltas = Vec::with_capacity(1 + 2 * FENCE_SLIDE_STEPS);
    slide_deltas.push(0.0);
    for step in 1..=FENCE_SLIDE_STEPS {
        let d = max_slide * (step as f64) / (FENCE_SLIDE_STEPS as f64);
        slide_deltas.push(d);
        slide_deltas.push(-d);
    }

    'outer: for &net_id in target_nets {
        for lp in &loops {
            let station_count = ((lp.total_len / spacing_f).floor() as usize).max(1);
            for k in 0..station_count {
                if budget_exhausted(placed, fence_cfg.max_vias)
                    || budget_exhausted(global_placed_before + placed, emi_cfg.max_vias)
                {
                    break 'outer;
                }

                let s_nom = (k as f64) * spacing_f;
                let nominal_pt = lp.sample(s_nom);

                // If nominal station is already covered within `spacing / 2` by an existing
                // same-net via or THT pad, skip without sliding.
                if has_same_net_via_or_tht_within(board, net_id, nominal_pt, vias, dedup_r) {
                    continue;
                }

                // Try nominal position, then bounded `±spacing / 4` local slide along the perimeter.
                for &delta in &slide_deltas {
                    let pt = if delta == 0.0 {
                        nominal_pt
                    } else {
                        lp.sample(s_nom + delta)
                    };

                    if delta != 0.0
                        && has_same_net_via_or_tht_within(board, net_id, pt, vias, dedup_r)
                    {
                        continue;
                    }
                    if pour_index.covered_layer_count(net_id, pt) < 2 {
                        continue;
                    }
                    if !is_emi_via_legal(board, net_id, pt, tracks, vias, extra) {
                        continue;
                    }
                    if !power_web_index.is_safe(board, net_id, pt, newly_placed) {
                        continue;
                    }

                    if let Some(via) = make_through_via(board, net_id, pt) {
                        vias.push(via.clone());
                        newly_placed.push(via);
                        placed += 1;
                    }
                    break;
                }
            }
        }
    }

    Ok(placed)
}

// =============================================================================
// Pass 3: Periodic Stitching Grid
// =============================================================================

fn run_stitch_grid_pass(
    ctx: &EmiContext<'_>,
    grid_cfg: &StitchGridConfig,
    vias: &mut Vec<Via>,
    newly_placed: &mut Vec<Via>,
    global_placed_before: usize,
) -> usize {
    let EmiContext {
        board,
        tracks,
        target_nets,
        pour_index,
        power_web_index,
        config: emi_cfg,
    } = *ctx;
    if grid_cfg.pitch_nm <= 0 || grid_cfg.max_vias == Some(0) {
        return 0;
    }

    let pitch = grid_cfg.pitch_nm;
    let half_pitch = pitch / 2;
    let dedup_r = (pitch as f64) * 0.5;
    let extra = emi_cfg.extra_clearance_nm.max(0);

    let ox = board.outline.min.x.0;
    let oy = board.outline.min.y.0;
    let max_x = board.outline.max.x.0;
    let max_y = board.outline.max.y.0;
    let mut placed = 0usize;

    'outer: for &net_id in target_nets {
        let mut row: i64 = 0;
        loop {
            let y = oy.saturating_add(row.saturating_mul(pitch));
            if y > max_y {
                break;
            }
            let x_offset = match grid_cfg.pattern {
                GridPattern::Orthogonal => 0,
                GridPattern::Staggered => {
                    if row % 2 != 0 {
                        half_pitch
                    } else {
                        0
                    }
                }
            };
            let mut col: i64 = 0;
            loop {
                let x = ox
                    .saturating_add(x_offset)
                    .saturating_add(col.saturating_mul(pitch));
                if x > max_x {
                    break;
                }

                if budget_exhausted(placed, grid_cfg.max_vias)
                    || budget_exhausted(global_placed_before + placed, emi_cfg.max_vias)
                {
                    break 'outer;
                }

                let pt = Point::nm(x, y);
                // Strict skip on blocked lattice points (no sliding).
                if pour_index.covered_layer_count(net_id, pt) >= 2
                    && !has_same_net_via_or_tht_within(board, net_id, pt, vias, dedup_r)
                    && is_emi_via_legal(board, net_id, pt, tracks, vias, extra)
                    && power_web_index.is_safe(board, net_id, pt, newly_placed)
                    && let Some(via) = make_through_via(board, net_id, pt)
                {
                    vias.push(via.clone());
                    newly_placed.push(via);
                    placed += 1;
                }

                col = col.saturating_add(1);
            }
            row = row.saturating_add(1);
        }
    }

    placed
}

#[cfg(test)]
mod tests {
    use pcb_core::{Board, Layer, LayerId, LayerRole, Nm, Point, Polygon, Rect, Track, Via};

    use super::*;
    use crate::filler::fill_zones;

    /// Build a simple 2-layer board with full F.Cu + B.Cu GND pours and 2 GND THT pads
    /// at the left edge so the pours are live.
    fn make_dual_gnd_board(w_mm: f64, h_mm: f64) -> (Board, NetId) {
        let mut b = Board::builder("dual_gnd", Rect::from_mm(0.0, 0.0, w_mm, h_mm));
        let gnd = b.add_net("GND");
        b.add_tht_pad(
            "G1",
            Point::mm(2.5, 2.5),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(gnd),
        );
        b.add_tht_pad(
            "G2",
            Point::mm(2.5, h_mm - 2.5),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            Some(gnd),
        );
        let zone_poly = Polygon::from_rect(Rect::from_mm(0.4, 0.4, w_mm - 0.4, h_mm - 0.4));
        b.add_zone(gnd, LayerId::TOP, zone_poly.clone(), Nm::from_um(250));
        b.add_zone(gnd, LayerId::BOTTOM, zone_poly, Nm::from_um(250));
        (b.build(), gnd)
    }

    #[test]
    fn default_emi_config_is_noop() {
        let (board, _) = make_dual_gnd_board(20.0, 20.0);
        let pour = fill_zones(&board, &[], &[]).expect("fill");
        let mut vias = Vec::new();
        let out = run_emi_stitching(&board, &pour, &[], &mut vias, &EmiStitchingConfig::default())
            .expect("emi");
        assert_eq!(out.total_placed(), 0);
        assert!(vias.is_empty());
    }

    #[test]
    fn target_nets_defaults_to_multi_layer_pours_and_respects_allowlist() {
        let mut b = Board::builder("target_nets", Rect::from_mm(0.0, 0.0, 24.0, 16.0));
        let gnd = b.add_net("GND");
        let vcc = b.add_net("VCC");
        let aux = b.add_net("AUX");
        b.add_tht_pad("G1", Point::mm(3.0, 8.0), Nm::from_mm(1.2), Nm::from_mm(0.6), Some(gnd));
        b.add_tht_pad("V1", Point::mm(12.0, 8.0), Nm::from_mm(1.2), Nm::from_mm(0.6), Some(vcc));
        b.add_tht_pad("A1", Point::mm(21.0, 8.0), Nm::from_mm(1.2), Nm::from_mm(0.6), Some(aux));

        // GND: 2 layers (eligible)
        b.add_zone(gnd, LayerId::TOP, Polygon::from_rect(Rect::from_mm(0.5, 0.5, 7.5, 15.5)), Nm::from_um(250));
        b.add_zone(gnd, LayerId::BOTTOM, Polygon::from_rect(Rect::from_mm(0.5, 0.5, 7.5, 15.5)), Nm::from_um(250));
        // VCC: 1 layer only (NOT eligible)
        b.add_zone(vcc, LayerId::TOP, Polygon::from_rect(Rect::from_mm(9.0, 0.5, 15.0, 15.5)), Nm::from_um(250));
        // AUX: 2 layers (eligible)
        b.add_zone(aux, LayerId::TOP, Polygon::from_rect(Rect::from_mm(16.5, 0.5, 23.5, 15.5)), Nm::from_um(250));
        b.add_zone(aux, LayerId::BOTTOM, Polygon::from_rect(Rect::from_mm(16.5, 0.5, 23.5, 15.5)), Nm::from_um(250));

        let mut board = b.build();
        board.rules.via_diameter = Nm::from_um(800);
        board.rules.via_drill = Nm::from_um(400);
        let pour = fill_zones(&board, &[], &[]).expect("fill");

        let default_targets = resolve_target_nets(&board, &pour, &EmiStitchingConfig::default());
        assert_eq!(default_targets, vec![gnd, aux]);

        let filtered = resolve_target_nets(
            &board,
            &pour,
            &EmiStitchingConfig {
                target_nets: Some(vec!["AUX".to_string(), "VCC".to_string()]),
                ..EmiStitchingConfig::default()
            },
        );
        assert_eq!(filtered, vec![aux]);
    }

    #[test]
    fn return_path_detects_reference_plane_jumps_clusters_and_skips_shared_plane() {
        // 4-layer Sig(0) - GND(1) - Sig(2) - GND(3)
        // Signal via V_SKIP transitions F.Cu(0) -> In2.Cu(2): both adjacent to In1.Cu(1) GND -> SKIP!
        // Signal vias V_JUMP1 (10, 10) and V_JUMP2 (11.2, 10) transition F.Cu(0) -> B.Cu(3):
        // F.Cu references In1.Cu(1), B.Cu references B.Cu(3) (disjoint!) -> QUALIFY!
        // Because V_JUMP2 is 1.2 mm from V_JUMP1, greedy cluster sharing should satisfy both
        // with 1 companion via (if placed between them or within 2.0 mm of both).
        let mut b = Board::builder("rp_4l", Rect::from_mm(0.0, 0.0, 30.0, 20.0)).custom_layers(vec![
            Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
            Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
            Layer::with_role(LayerId(2), "In2.Cu", LayerRole::Signal),
            Layer::with_role(LayerId(3), "B.Cu", LayerRole::Signal),
        ]);
        let gnd = b.add_net("GND");
        let sig1 = b.add_net("SIG1");
        let sig2 = b.add_net("SIG2");
        let sig3 = b.add_net("SIG3");

        b.add_tht_pad("G1", Point::mm(2.0, 2.0), Nm::from_mm(1.2), Nm::from_mm(0.6), Some(gnd));
        let full = Polygon::from_rect(Rect::from_mm(0.4, 0.4, 29.6, 19.6));
        b.add_zone(gnd, LayerId(1), full.clone(), Nm::from_um(250));
        b.add_zone(gnd, LayerId(3), full, Nm::from_um(250));
        let board = b.build();

        let make_sig_via = |net: NetId, pt: Point| Via {
            net,
            position: pt,
            diameter: board.rules.via_diameter,
            drill: board.rules.via_drill,
            start_layer: LayerId(0),
            end_layer: LayerId(3),
        };
        let make_tr = |net: NetId, layer: LayerId, a: Point, c: Point| Track {
            net,
            layer,
            start: a,
            end: c,
            width: Nm::from_um(250),
        };

        let p_skip = Point::mm(24.0, 10.0);
        let p_jump1 = Point::mm(10.0, 10.0);
        let p_jump2 = Point::mm(11.0, 10.0); // 1.0 mm away from p_jump1

        let tracks = vec![
            // V_SKIP: F.Cu(0) -> In2.Cu(2) (shares In1.Cu GND reference)
            make_tr(sig1, LayerId(0), Point::mm(22.0, 10.0), p_skip),
            make_tr(sig1, LayerId(2), p_skip, Point::mm(26.0, 10.0)),
            // V_JUMP1: F.Cu(0) -> B.Cu(3) (jumps In1.Cu -> B.Cu)
            make_tr(sig2, LayerId(0), Point::mm(8.0, 10.0), p_jump1),
            make_tr(sig2, LayerId(3), p_jump1, Point::mm(10.0, 12.5)),
            // V_JUMP2: F.Cu(0) -> B.Cu(3) (jumps In1.Cu -> B.Cu, clustered near V_JUMP1)
            make_tr(sig3, LayerId(0), Point::mm(11.0, 7.5), p_jump2),
            make_tr(sig3, LayerId(3), p_jump2, Point::mm(13.0, 10.0)),
        ];
        let mut vias = vec![
            make_sig_via(sig1, p_skip),
            make_sig_via(sig2, p_jump1),
            make_sig_via(sig3, p_jump2),
        ];

        let pour = fill_zones(&board, &tracks, &vias).expect("fill");
        let cfg = EmiStitchingConfig {
            return_path: Some(ReturnPathStitchConfig::default()),
            ..EmiStitchingConfig::default()
        };
        let out = run_emi_stitching(&board, &pour, &tracks, &mut vias, &cfg).expect("emi");

        // V_SKIP must get 0 companion vias; V_JUMP1 gets 1 within 2.0 mm, and if it is
        // within 2.0 mm of V_JUMP2 as well, V_JUMP2 shares it (total 1 or at most 2 if
        // placed on the far side of V_JUMP1 > 2.0 mm from V_JUMP2).
        let gnd_vias: Vec<&Via> = vias.iter().filter(|v| v.net == gnd).collect();
        assert_eq!(out.return_path_vias, gnd_vias.len());
        assert!(!gnd_vias.is_empty());
        // No GND via placed near V_SKIP!
        assert!(
            gnd_vias
                .iter()
                .all(|v| v.position.distance_nm(p_skip) > 5_000_000.0),
            "V_SKIP shares In1.Cu reference plane and must not receive a return-path via"
        );
        // Every qualifying jump via has a GND companion within 2.0 mm.
        assert!(
            gnd_vias
                .iter()
                .any(|v| v.position.distance_nm(p_jump1) <= 2_000_000.0)
        );
        assert!(
            gnd_vias
                .iter()
                .any(|v| v.position.distance_nm(p_jump2) <= 2_000_000.0)
        );
        // Cluster sharing: since p_jump1 and p_jump2 are 1.0 mm apart and ring search tries
        // angle 0 (+X) first (or ±Y), the first via near p_jump1 is <= 2.0 mm from p_jump2!
        assert_eq!(
            gnd_vias.len(),
            1,
            "expected greedy cluster sharing to satisfy both 1.0 mm-apart vias with 1 companion via"
        );
    }

    #[test]
    fn via_fence_respects_inset_clamping_spacing_dedup_slide_and_cutouts() {
        let mut b = Board::builder("fence", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let gnd = b.add_net("GND");
        let sig = b.add_net("SIG");
        b.add_tht_pad("G1", Point::mm(3.0, 10.0), Nm::from_mm(1.2), Nm::from_mm(0.6), Some(gnd));
        // Add a cutout in the middle of the board (7..13, 7..13).
        b.add_cutout(Polygon::from_rect(Rect::from_mm(7.0, 7.0, 13.0, 13.0)));
        // Place a blocking foreign SMD pad right on the bottom fence line at (3.95, 0.95)
        // to exercise bounded ±spacing/4 local slide!
        b.add_smd_circle_pad(
            "BLK",
            Point::mm(3.95, 0.95),
            Nm::from_mm(0.8),
            LayerId::TOP,
            Some(sig),
        );
        let zone_poly = Polygon::from_rect(Rect::from_mm(0.4, 0.4, 19.6, 19.6));
        b.add_zone(gnd, LayerId::TOP, zone_poly.clone(), Nm::from_um(250));
        b.add_zone(gnd, LayerId::BOTTOM, zone_poly, Nm::from_um(250));
        let board = b.build();

        let pour = fill_zones(&board, &[], &[]).expect("fill");

        // 1. Default include_cutouts: false, clamped perimeter_offset_nm: Some(0)
        let mut vias_outer_only = Vec::new();
        let cfg_outer = EmiStitchingConfig {
            edge_fence: Some(ViaFenceConfig {
                spacing_nm: 3_000_000,
                perimeter_offset_nm: Some(0), // must clamp to legal minimum!
                include_cutouts: false,
                max_vias: None,
            }),
            ..EmiStitchingConfig::default()
        };
        let out_outer =
            run_emi_stitching(&board, &pour, &[], &mut vias_outer_only, &cfg_outer).expect("emi");
        assert!(out_outer.fence_vias >= 12);

        // Every placed via must respect edge clearance (clamping worked) and spacing/2 dedup.
        let min_edge_req =
            board.rules.edge_clearance.0 as f64 + board.rules.via_diameter.half_f64();
        for (i, v) in vias_outer_only.iter().enumerate() {
            assert!(
                point_to_board_margin_nm(v.position, &board) >= min_edge_req,
                "clamped fence via {i} violated board edge clearance"
            );
            for (j, other) in vias_outer_only.iter().enumerate().skip(i + 1) {
                assert!(
                    v.position.distance_nm(other.position) >= 1_499_000.0,
                    "fence vias {i} and {j} violated spacing/2 deduplication"
                );
            }
        }

        // 2. With include_cutouts: true, strictly more fence vias are placed around the cutout.
        let mut vias_with_cutouts = Vec::new();
        let cfg_cutouts = EmiStitchingConfig {
            edge_fence: Some(ViaFenceConfig {
                spacing_nm: 3_000_000,
                perimeter_offset_nm: None,
                include_cutouts: true,
                max_vias: None,
            }),
            ..EmiStitchingConfig::default()
        };
        let out_cutouts = run_emi_stitching(&board, &pour, &[], &mut vias_with_cutouts, &cfg_cutouts)
            .expect("emi");
        assert!(
            out_cutouts.fence_vias > out_outer.fence_vias,
            "include_cutouts=true should add fence vias around the interior cutout ({} vs {})",
            out_cutouts.fence_vias,
            out_outer.fence_vias
        );
    }

    #[test]
    fn periodic_grid_staggered_vs_orthogonal_pitch_dedup_and_strict_skip() {
        let (board, gnd) = make_dual_gnd_board(20.0, 20.0);
        let pour = fill_zones(&board, &[], &[]).expect("fill");

        // Orthogonal 5.0 mm grid anchored at (0, 0)
        let mut vias_ortho = Vec::new();
        let cfg_ortho = EmiStitchingConfig {
            grid: Some(StitchGridConfig {
                pitch_nm: 5_000_000,
                pattern: GridPattern::Orthogonal,
                max_vias: None,
            }),
            ..EmiStitchingConfig::default()
        };
        let out_ortho =
            run_emi_stitching(&board, &pour, &[], &mut vias_ortho, &cfg_ortho).expect("ortho");
        assert!(out_ortho.grid_vias >= 6);
        for v in &vias_ortho {
            assert_eq!(v.net, gnd);
            assert_eq!(v.position.x.0 % 5_000_000, 0, "orthogonal x must be on 5mm lattice");
            assert_eq!(v.position.y.0 % 5_000_000, 0, "orthogonal y must be on 5mm lattice");
        }

        // Staggered 5.0 mm grid anchored at (0, 0): odd rows (y=5, 15) must have x % 5mm == 2.5mm
        let mut vias_stag = Vec::new();
        let cfg_stag = EmiStitchingConfig {
            grid: Some(StitchGridConfig {
                pitch_nm: 5_000_000,
                pattern: GridPattern::Staggered,
                max_vias: None,
            }),
            ..EmiStitchingConfig::default()
        };
        let out_stag =
            run_emi_stitching(&board, &pour, &[], &mut vias_stag, &cfg_stag).expect("stag");
        assert!(out_stag.grid_vias >= 6);
        let mut saw_staggered_row = false;
        for v in &vias_stag {
            let row = v.position.y.0 / 5_000_000;
            if row % 2 == 1 {
                assert_eq!(
                    v.position.x.0 % 5_000_000,
                    2_500_000,
                    "staggered odd row must be offset by pitch/2 (2.5 mm)"
                );
                saw_staggered_row = true;
            } else {
                assert_eq!(v.position.x.0 % 5_000_000, 0);
            }
        }
        assert!(saw_staggered_row);

        // Strict skip: place a foreign track right through (10, 10) -> (10, 10) must be skipped
        // without sliding off-lattice!
        let sig = NetId(99);
        let blocker = vec![Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(9.0, 10.0),
            end: Point::mm(11.0, 10.0),
            width: Nm::from_um(300),
        }];
        let mut vias_blocked = Vec::new();
        let _ = run_emi_stitching(&board, &pour, &blocker, &mut vias_blocked, &cfg_ortho)
            .expect("blocked");
        assert!(
            vias_blocked.iter().all(|v| v.position != Point::mm(10.0, 10.0)),
            "blocked lattice point (10, 10) must be strictly skipped"
        );
        assert!(
            vias_blocked
                .iter()
                .all(|v| v.position.x.0 % 5_000_000 == 0 && v.position.y.0 % 5_000_000 == 0),
            "grid must never slide off lattice points"
        );
    }

    #[test]
    fn max_vias_and_extra_clearance_are_enforced() {
        let (board, _) = make_dual_gnd_board(25.0, 25.0);
        let pour = fill_zones(&board, &[], &[]).expect("fill");

        // Per-sub-config cap
        let mut vias_sub = Vec::new();
        let cfg_sub = EmiStitchingConfig {
            edge_fence: Some(ViaFenceConfig {
                max_vias: Some(3),
                ..ViaFenceConfig::default()
            }),
            grid: Some(StitchGridConfig {
                max_vias: Some(2),
                ..StitchGridConfig::default()
            }),
            ..EmiStitchingConfig::default()
        };
        let out_sub =
            run_emi_stitching(&board, &pour, &[], &mut vias_sub, &cfg_sub).expect("sub cap");
        assert_eq!(out_sub.fence_vias, 3);
        assert_eq!(out_sub.grid_vias, 2);
        assert_eq!(vias_sub.len(), 5);

        // Global cap overrides combined sub-config budgets
        let mut vias_global = Vec::new();
        let cfg_global = EmiStitchingConfig {
            max_vias: Some(4),
            edge_fence: Some(ViaFenceConfig::default()),
            grid: Some(StitchGridConfig::default()),
            ..EmiStitchingConfig::default()
        };
        let out_global =
            run_emi_stitching(&board, &pour, &[], &mut vias_global, &cfg_global).expect("global cap");
        assert_eq!(out_global.total_placed(), 4);
        assert_eq!(vias_global.len(), 4);

        // Extra clearance pushes fence inward and blocks candidates near foreign tracks
        let sig = NetId(99);
        let blocker = vec![Track {
            net: sig,
            layer: LayerId::TOP,
            start: Point::mm(10.0, 9.0),
            end: Point::mm(10.0, 11.0),
            width: Nm::from_um(250),
        }];
        // Lattice point (10, 10) is on the track, while (10, 15) is 4 mm away; with
        // extra_clearance_nm = 5 mm, even (10, 15) is blocked!
        let mut vias_extra = Vec::new();
        let cfg_extra = EmiStitchingConfig {
            extra_clearance_nm: 5_000_000,
            grid: Some(StitchGridConfig {
                pitch_nm: 5_000_000,
                pattern: GridPattern::Orthogonal,
                max_vias: None,
            }),
            ..EmiStitchingConfig::default()
        };
        let _ = run_emi_stitching(&board, &pour, &blocker, &mut vias_extra, &cfg_extra)
            .expect("extra clr");
        assert!(
            vias_extra
                .iter()
                .all(|v| point_to_segment_distance_nm(v.position, blocker[0].segment()) >= 5_000_000.0)
        );
    }

    #[test]
    fn foreign_power_layer_antipad_web_check_rejects_pinch_candidates() {
        // 4-layer board: F.Cu(0) GND, In1.Cu(1) GND Power, In2.Cu(2) +3V3 Power (narrow 2.2 mm
        // strip from y=9..11.2!), B.Cu(3) GND.
        // With via_diameter=0.8 mm (r=0.4), clearance=0.25 mm -> Anti-Pad r ≈ 0.66 mm (diam 1.32 mm).
        // Inside a 2.2 mm wide +3V3 strip (half-width 1.1 mm), a GND via at y=10.0 leaves
        // (1.1 - 0.66) = 0.44 mm web >= 0.25 mm min_thickness -> ALLOWED if alone,
        // whereas at y=10.5 (0.7 mm from strip top edge) it leaves 0.7 - 0.66 = 0.04 mm < 0.25 mm -> REJECTED!
        // And two adjacent GND vias 1.5 mm apart inside the strip have 1.5 - 2*0.66 = 0.18 mm < 0.25 mm -> 2nd REJECTED!
        let mut b = Board::builder("web_check", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).custom_layers(vec![
            Layer::with_role(LayerId(0), "F.Cu", LayerRole::Signal),
            Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power),
            Layer::with_role(LayerId(2), "In2.Cu", LayerRole::Power),
            Layer::with_role(LayerId(3), "B.Cu", LayerRole::Signal),
        ]);
        let gnd = b.add_net("GND");
        let v33 = b.add_net("+3V3");

        b.add_tht_pad("G1", Point::mm(2.0, 2.0), Nm::from_mm(1.2), Nm::from_mm(0.6), Some(gnd));
        b.add_tht_pad("V1", Point::mm(2.0, 10.0), Nm::from_mm(1.2), Nm::from_mm(0.6), Some(v33));

        let full = Polygon::from_rect(Rect::from_mm(0.4, 0.4, 19.6, 19.6));
        b.add_zone(gnd, LayerId(0), full.clone(), Nm::from_um(250));
        b.add_zone(gnd, LayerId(1), full.clone(), Nm::from_um(250));
        b.add_zone(gnd, LayerId(3), full, Nm::from_um(250));

        // Narrow +3V3 Power Layer strip: x=1..19, y=8.9..11.1 (width 2.2 mm, min_thickness 0.25 mm).
        let mut z_v33 = pcb_core::ZoneOutline::new(
            v33,
            LayerId(2),
            Polygon::from_rect(Rect::from_mm(1.0, 8.9, 19.0, 11.1)),
            Nm::from_um(250),
        );
        z_v33.min_thickness = Nm::from_um(250);
        b.add_zone_outline(z_v33);

        let mut board = b.build();
        board.rules.via_diameter = Nm::from_um(800);
        board.rules.via_drill = Nm::from_um(400);
        let pour = fill_zones(&board, &[], &[]).expect("fill");
        let web_idx = ForeignPowerZoneIndex::build(&board, &pour);

        // Center of strip at (10.0, 10.0): distance to top/bottom edge is 1.1 mm > 0.66 + 0.25 = 0.91 mm -> SAFE.
        assert!(
            web_idx.is_safe(&board, gnd, Point::mm(10.0, 10.0), &[]),
            "center of 2.2 mm strip should leave >= 0.25 mm web"
        );
        // Near edge of strip at (10.0, 10.5): distance to top edge is 0.6 mm < 0.91 mm -> REJECTED!
        assert!(
            !web_idx.is_safe(&board, gnd, Point::mm(10.0, 10.5), &[]),
            "candidate leaving < min_thickness web to foreign Power Layer boundary must be rejected"
        );
        // Second EMI via 1.5 mm away at (11.5, 10.0) when (10.0, 10.0) was already placed:
        // web between Anti-Pads is 1.5 - 2*0.66 = 0.18 mm < 0.25 mm -> REJECTED!
        let first_via = make_through_via(&board, gnd, Point::mm(10.0, 10.0)).unwrap();
        assert!(
            !web_idx.is_safe(&board, gnd, Point::mm(11.5, 10.0), std::slice::from_ref(&first_via)),
            "candidate pinching web between two foreign Anti-Pads must be rejected"
        );
        // Second EMI via 2.0 mm away at (12.0, 10.0): web is 2.0 - 2*0.66 = 0.68 mm >= 0.25 mm -> SAFE!
        assert!(
            web_idx.is_safe(&board, gnd, Point::mm(12.0, 10.0), &[first_via]),
            "candidate leaving >= min_thickness web between Anti-Pads should be allowed"
        );
        // Far outside the +3V3 strip at (10.0, 4.0): does not touch +3V3 at all -> SAFE!
        assert!(web_idx.is_safe(&board, gnd, Point::mm(10.0, 4.0), &[]));
    }

    #[test]
    fn execution_order_is_return_path_then_fence_then_grid() {
        // 2-layer dual-GND board with a layer-changing signal Through-Via in the interior.
        let (board, _) = make_dual_gnd_board(24.0, 20.0);
        let sig = NetId(42);
        let sig_pos = Point::mm(12.0, 10.0);
        let tracks = vec![
            Track {
                net: sig,
                layer: LayerId::TOP,
                start: Point::mm(10.0, 10.0),
                end: sig_pos,
                width: Nm::from_um(250),
            },
            Track {
                net: sig,
                layer: LayerId::BOTTOM,
                start: sig_pos,
                end: Point::mm(14.0, 10.0),
                width: Nm::from_um(250),
            },
        ];
        let base_vias = vec![Via {
            net: sig,
            position: sig_pos,
            diameter: board.rules.via_diameter,
            drill: board.rules.via_drill,
            start_layer: LayerId::TOP,
            end_layer: LayerId::BOTTOM,
        }];
        let pour = fill_zones(&board, &tracks, &base_vias).expect("fill");

        // Budget of 1 with all three enabled -> Pass 1 (Return-Path) wins.
        let mut vias1 = base_vias.clone();
        let cfg1 = EmiStitchingConfig {
            max_vias: Some(1),
            ..EmiStitchingConfig::recommended()
        };
        let out1 = run_emi_stitching(&board, &pour, &tracks, &mut vias1, &cfg1).expect("order 1");
        assert_eq!(out1.return_path_vias, 1);
        assert_eq!(out1.fence_vias, 0);
        assert_eq!(out1.grid_vias, 0);

        // Budget of 1 with Return-Path disabled -> Pass 2 (Via Fence) wins over Pass 3 (Grid).
        let mut vias2 = base_vias.clone();
        let cfg2 = EmiStitchingConfig {
            max_vias: Some(1),
            return_path: None,
            edge_fence: Some(ViaFenceConfig::default()),
            grid: Some(StitchGridConfig::default()),
            ..EmiStitchingConfig::default()
        };
        let out2 = run_emi_stitching(&board, &pour, &tracks, &mut vias2, &cfg2).expect("order 2");
        assert_eq!(out2.return_path_vias, 0);
        assert_eq!(out2.fence_vias, 1);
        assert_eq!(out2.grid_vias, 0);
    }

    #[test]
    fn via_fence_local_slide_recovers_blocked_station_within_quarter_spacing() {
        // 20x20 mm dual-GND board. With default via_diameter=0.6 mm (r=0.3) and
        // edge_clearance=0.25 mm (or whatever Board::builder default is), compute the exact
        // nominal fence point at station k=1 on the bottom edge and block ONLY that exact
        // nominal point with a small foreign SMD pad. Local slide (±spacing/4 = ±0.75 mm)
        // must still place a fence via within 0.75 mm of that station.
        let mut b = Board::builder("fence_slide", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let gnd = b.add_net("GND");
        let sig = b.add_net("SIG");
        b.add_tht_pad("G1", Point::mm(10.0, 10.0), Nm::from_mm(1.2), Nm::from_mm(0.6), Some(gnd));
        let zone_poly = Polygon::from_rect(Rect::from_mm(0.3, 0.3, 19.7, 19.7));
        b.add_zone(gnd, LayerId::TOP, zone_poly.clone(), Nm::from_um(250));
        b.add_zone(gnd, LayerId::BOTTOM, zone_poly, Nm::from_um(250));
        let mut board_probe = b.build();

        let emi_cfg = EmiStitchingConfig {
            edge_fence: Some(ViaFenceConfig::default()),
            ..EmiStitchingConfig::default()
        };
        let loops = build_fence_loops(&board_probe, &emi_cfg, emi_cfg.edge_fence.as_ref().unwrap())
            .expect("loops");
        let blocked_nom = loops[0].sample(3_000_000.0);

        // Place a small foreign SMD pad right on `blocked_nom` so delta=0 is illegal,
        // while sliding along the perimeter within ±0.75 mm is legal!
        board_probe.pads.push(pcb_core::Pad {
            id: pcb_core::PadId(99),
            name: "BLK".to_string(),
            position: blocked_nom,
            shape: pcb_core::PadShape::Circle {
                diameter: Nm::from_um(300),
            },
            rotation_mdeg: 0,
            drill: None,
            layers: pcb_core::LayerSet::Single(LayerId::TOP),
            net: Some(sig),
            zone_connect: None,
        });
        let board = board_probe;

        let pour = fill_zones(&board, &[], &[]).expect("fill");
        let mut vias = Vec::new();
        let out = run_emi_stitching(&board, &pour, &[], &mut vias, &emi_cfg).expect("slide");
        assert!(out.fence_vias >= 12);

        // Verify a fence via was slid near `blocked_nom` (not at exact `blocked_nom`, but
        // within ±spacing/4 = 0.75 mm).
        let nearest = vias
            .iter()
            .map(|v| v.position.distance_nm(blocked_nom))
            .fold(f64::INFINITY, f64::min);
        assert!(
            nearest > 100_000.0 && nearest <= 750_000.0 + 5_000.0,
            "expected slid fence via within (0.1 mm, 0.75 mm] of blocked station, got {:.3} mm",
            nearest / 1_000_000.0
        );
    }
}
