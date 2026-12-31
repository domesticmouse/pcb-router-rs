mod builder;
mod types;
mod validate;

#[cfg(test)]
mod tests;

pub use builder::BoardBuilder;
pub use types::{
    CopperGraphic, CopperGraphicShape, DesignRules, DrillShape, IslandRemoval, Keepout,
    KeepoutRestrictions, Layer, LayerRole, LayerSet, Net, Pad, PadConnection, PadIdentity,
    PadMaskSides, PadProperty, PadShape, ViaInPadPolicy, ViaProtection, ZoneOutline,
};
pub use validate::BoardValidationError;

use std::collections::HashMap;

use crate::geom::{Point, Polygon, Rect};
use crate::ids::{LayerId, NetId, PadId};
use crate::solution::Via;
use crate::units::Nm;

/// Immutable PCB input description passed into any `Router`.
///
/// Designed as a self-contained, owned, `Send + Sync` value type with no
/// internal lifetimes so it maps cleanly across FFI boundaries (such as PyO3).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Board {
    /// Human-readable board name.
    pub name: String,
    /// Axis-aligned bounding box of the **Board Outline**.
    pub outline: Rect,
    /// Exact outer boundary polygon when the board is non-rectangular (`Edge.Cuts`).
    /// When `None`, the outer boundary is the exact rectangle `outline`.
    pub outline_polygon: Option<Polygon>,
    /// Interior board cutouts / slots on `Edge.Cuts`.
    pub cutouts: Vec<Polygon>,
    /// Copper layers in top-to-bottom stackup order.
    pub layers: Vec<Layer>,
    /// Electrical nets defined on the board.
    pub nets: Vec<Net>,
    /// Component pads (SMD, THT, and NPTH) placed on the board.
    pub pads: Vec<Pad>,
    /// Routing **Keepout** regions restricting tracks, vias, and/or copper pours.
    pub keepouts: Vec<Keepout>,
    /// Fixed, netless **Copper Graphics** (`*.Cu` board and footprint graphic primitives).
    pub copper_graphics: Vec<CopperGraphic>,
    /// Copper **Zone Outlines** defined on the board (e.g., GND/power pours).
    pub zones: Vec<ZoneOutline>,
    /// Sorted list of [`PadId`]s whose KiCad footprint pad enables auto-generated **Teardrops**
    /// (`(teardrops ... (enabled yes))`), used by `pcb-pour` to reserve foreign teardrop copper
    /// envelopes matching `kicad-cli --refill-zones`.
    pub teardrop_pads: Vec<PadId>,
    /// Global **Routing Target** and **DRC Floor** design rules.
    pub rules: DesignRules,
}

impl Board {
    /// Start building a board with the given name and outline rectangle.
    pub fn builder(name: impl Into<String>, outline: Rect) -> BoardBuilder {
        BoardBuilder::new(name, outline)
    }

    /// Number of copper layers in this board's stackup.
    #[inline]
    pub fn layer_count(&self) -> usize {
        self.layers.len()
    }

    /// Returns `true` when `id` has KiCad auto-generated **Teardrops** enabled.
    #[inline]
    pub fn pad_has_teardrops(&self, id: PadId) -> bool {
        self.teardrop_pads.binary_search(&id).is_ok()
    }

    /// Outermost top copper layer in this board's stackup, if any.
    #[inline]
    pub fn top_layer(&self) -> Option<LayerId> {
        self.layers.first().map(|l| l.id)
    }

    /// Outermost bottom copper layer in this board's stackup, if any.
    #[inline]
    pub fn bottom_layer(&self) -> Option<LayerId> {
        self.layers.last().map(|l| l.id)
    }

    /// Look up a net by its [`NetId`].
    pub fn net(&self, id: NetId) -> Option<&Net> {
        if let Some(idx) = id.0.checked_sub(1)
            && let Some(net) = self.nets.get(idx as usize).filter(|n| n.id == id)
        {
            return Some(net);
        }
        self.nets.iter().find(|n| n.id == id)
    }

    /// Iterate over all pads belonging to electrical net `id`.
    pub fn pads_on_net(&self, id: NetId) -> impl Iterator<Item = &Pad> {
        self.pads.iter().filter(move |p| p.net == Some(id))
    }

    /// Test whether `p` lies inside the board substrate (within outer boundary and outside cutouts).
    pub fn contains_point(&self, p: Point) -> bool {
        if !self.outline.contains_point(p) {
            return false;
        }
        if let Some(poly) = &self.outline_polygon
            && !poly.contains_point(p)
        {
            return false;
        }
        for cutout in &self.cutouts {
            if cutout.contains_point(p) {
                return false;
            }
        }
        for pad in &self.pads {
            if pad.is_npth_oval_slot()
                && crate::distance::point_to_pad_drill_signed_margin_nm(p, pad)
                    .is_some_and(|m| m <= 0.0)
            {
                return false;
            }
        }
        true
    }

    /// Effective **Routing Target** trace width for a net (per-net override or global default).
    pub fn effective_trace_width(&self, id: NetId) -> Nm {
        self.net(id)
            .and_then(|n| n.trace_width)
            .unwrap_or(self.rules.trace_width)
    }

    /// Effective **Routing Target** via outer diameter for a net (per-net override or global default).
    pub fn effective_via_diameter(&self, id: NetId) -> Nm {
        self.net(id)
            .and_then(|n| n.via_diameter)
            .unwrap_or(self.rules.via_diameter)
    }

    /// Effective **Routing Target** via drill diameter for a net (per-net override or global default).
    pub fn effective_via_drill(&self, id: NetId) -> Nm {
        self.net(id)
            .and_then(|n| n.via_drill)
            .unwrap_or(self.rules.via_drill)
    }

    /// Effective **DRC Floor** minimum trace width for a net, resolved in three tiers:
    /// `net.min_trace_width` -> `rules.min_trace_width` -> `net.trace_width.unwrap_or(rules.trace_width)`.
    pub fn effective_min_trace_width(&self, id: NetId) -> Nm {
        match self.net(id) {
            Some(net) => net
                .min_trace_width
                .or(self.rules.min_trace_width)
                .or(net.trace_width)
                .unwrap_or(self.rules.trace_width),
            None => self.rules.effective_min_trace_width(),
        }
    }

    /// Descending **Neckdown** width ladder for a net entering or escaping `pad`.
    ///
    /// Evaluates `[active_w, pad.shape.min_extent(), rules.trace_width, floor]`,
    /// clamped to `[floor, active_w]`, sorted strictly descending, and deduplicated.
    /// When `effective_min_trace_width(net_id) == Nm::ZERO`, `floor` falls back to
    /// `rules.trace_width` (capped at `active_w`) so routers never emit zero-width copper.
    pub fn neckdown_width_ladder(&self, net_id: NetId, pad: &Pad) -> Vec<Nm> {
        let active_w = self.effective_trace_width(net_id);
        let raw_floor = self.effective_min_trace_width(net_id);
        let floor = if raw_floor > Nm::ZERO {
            raw_floor
        } else {
            self.rules.trace_width
        }
        .min(active_w);

        let mut ladder = vec![
            active_w,
            pad.shape.min_extent().clamp(floor, active_w),
            self.rules.trace_width.clamp(floor, active_w),
            floor,
        ];
        ladder.sort_unstable_by(|a, b| b.cmp(a));
        ladder.dedup();
        ladder
    }

    /// Effective **Edge-to-Edge Clearance** between two nets:
    /// `max(effective_min_clearance, net_a_or_default, net_b_or_default)`.
    ///
    /// Tighter named netclasses at or above `rules.effective_min_clearance()` are
    /// honored when both nets specify tighter clearances, while `None` (unconnected
    /// or default-class copper) uses `rules.clearance`.
    pub fn effective_clearance(&self, a: Option<NetId>, b: Option<NetId>) -> Nm {
        let floor = self.rules.effective_min_clearance();
        let net_clr = |id: Option<NetId>| {
            id.and_then(|nid| self.net(nid))
                .and_then(|n| n.clearance)
                .unwrap_or(self.rules.clearance)
        };
        floor.max(net_clr(a)).max(net_clr(b))
    }

    /// Effective **Edge-to-Edge Clearance** between `pad` and a foreign copper feature on
    /// `other_net` (track or via), implementing KiCad 10 tier-override precedence (ADR 0019):
    ///
    /// - When `pad.clearance` is `Some(c)`: returns `c.max(rules.effective_min_clearance())`,
    ///   overriding foreign netclass clearances in either direction (tightening fine-pitch pads
    ///   or enlarging fiducials/NPTH clearances), bounded below only by the board **DRC Floor**.
    /// - When `pad.clearance` is `None`: falls back to [`Board::effective_clearance`].
    #[inline]
    pub fn effective_pad_clearance(&self, pad: &Pad, other_net: Option<NetId>) -> Nm {
        if let Some(local) = pad.clearance {
            local.max(self.rules.effective_min_clearance())
        } else {
            self.effective_clearance(pad.net, other_net)
        }
    }

    /// Effective **Edge-to-Edge Clearance** between two pads `a` and `b`, implementing KiCad 10
    /// tier-override precedence (ADR 0019):
    ///
    /// - When both pads carry local overrides: `ca.max(cb).max(rules.effective_min_clearance())`.
    /// - When exactly one pad carries a local override: `c.max(rules.effective_min_clearance())`.
    /// - When neither carries a local override: falls back to [`Board::effective_clearance`].
    #[inline]
    pub fn effective_pad_pair_clearance(&self, a: &Pad, b: &Pad) -> Nm {
        let floor = self.rules.effective_min_clearance();
        match (a.clearance, b.clearance) {
            (Some(ca), Some(cb)) => ca.max(cb).max(floor),
            (Some(c), None) | (None, Some(c)) => c.max(floor),
            (None, None) => self.effective_clearance(a.net, b.net),
        }
    }

    /// Effective **Edge-to-Edge Clearance** between `pad` and a poured **Filled Copper Zone** on
    /// `zone_net` with optional zone clearance override `zone_clearance`, implementing KiCad 10
    /// tier-override precedence (ADR 0019):
    ///
    /// - When `pad.clearance` is `Some(c)`: returns `c.max(rules.effective_min_clearance())`,
    ///   overriding both foreign netclass clearances and zone `(connect_pads (clearance ...))`
    ///   in either direction (for foreign/NPTH **Anti-Pads** and same-net `PadConnection::None`
    ///   pads; same-net `Thermal`/`Solid` pours ignore `Pad::clearance`).
    /// - When `pad.clearance` is `None`: falls back to
    ///   `effective_clearance(Some(zone_net), pad.net).max(zone_clearance.unwrap_or(Nm::ZERO))`.
    #[inline]
    pub fn effective_pad_zone_clearance(
        &self,
        pad: &Pad,
        zone_net: NetId,
        zone_clearance: Option<Nm>,
    ) -> Nm {
        if let Some(local) = pad.clearance {
            local.max(self.rules.effective_min_clearance())
        } else {
            self.effective_clearance(Some(zone_net), pad.net)
                .max(zone_clearance.unwrap_or(Nm::ZERO))
        }
    }

    /// Precompute per-pad **Exposed Thermal Pad** classification flags (`flags.len() == self.pads.len()`).
    ///
    /// A **Surface-Mount Pad (SMD)** is classified as an **Exposed Thermal Pad** when EITHER:
    /// 1. It carries an explicit [`PadProperty::Heatsink`] property, OR
    /// 2. Its [`PadIdentity`] is present and it matches `/kicad`'s `_find_thermal_pads`
    ///    footprint geometric + net heuristic (non-DNP/non-board-only footprint with `>= 3` pads,
    ///    excluding `BT`/`TP`/`J` reference prefixes, `area >= 2.0 mm²` for `EP`/`0`/`""` or
    ///    `>= 3x` median sibling SMD area, or `area > 6.0 mm²` on a ground/power net, and
    ///    `area >= 2.0 * mean_smd_area`).
    #[must_use]
    pub fn exposed_thermal_pad_flags(&self) -> Vec<bool> {
        let mut flags = vec![false; self.pads.len()];

        // Group KiCad-imported pads by footprint reference designator.
        let mut fp_pads: HashMap<&str, Vec<usize>> = HashMap::new();
        for (idx, pad) in self.pads.iter().enumerate() {
            if pad.is_smd() && pad.property == PadProperty::Heatsink {
                flags[idx] = true;
            }
            if let Some(id) = &pad.identity {
                fp_pads.entry(id.refdes.as_str()).or_default().push(idx);
            }
        }

        for (refdes, indices) in fp_pads {
            if indices.len() < 3 {
                continue;
            }
            if indices.iter().any(|&i| {
                self.pads[i]
                    .identity
                    .as_ref()
                    .is_some_and(|id| id.dnp_or_board_only)
            }) {
                continue;
            }
            let prefix: String = refdes
                .chars()
                .take_while(|c| c.is_ascii_alphabetic())
                .map(|c| c.to_ascii_uppercase())
                .collect();
            if matches!(prefix.as_str(), "BT" | "TP" | "J") {
                continue;
            }

            let mut smd_areas: Vec<(usize, &str, f64)> = Vec::new();
            for &idx in &indices {
                let pad = &self.pads[idx];
                if !pad.is_smd() {
                    continue;
                }
                let area = pad_nominal_area_mm2(&pad.shape);
                if area > 0.0 {
                    let num = pad.identity.as_ref().map_or("", |id| id.number.as_str());
                    smd_areas.push((idx, num, area));
                }
            }
            if smd_areas.is_empty() {
                continue;
            }

            let avg_area =
                smd_areas.iter().map(|(_, _, a)| *a).sum::<f64>() / smd_areas.len() as f64;

            for &(idx, pad_num, area) in &smd_areas {
                if flags[idx] {
                    continue;
                }
                let mut is_ep =
                    pad_num.is_empty() || pad_num == "0" || pad_num.eq_ignore_ascii_case("EP");
                if !is_ep {
                    let mut other_areas: Vec<f64> = smd_areas
                        .iter()
                        .filter(|&&(_, num, _)| num != pad_num)
                        .map(|&(_, _, a)| a)
                        .collect();
                    if !other_areas.is_empty() {
                        other_areas.sort_by(f64::total_cmp);
                        let median_signal = other_areas[other_areas.len() / 2];
                        if median_signal > 0.0 && area >= median_signal * 3.0 {
                            is_ep = true;
                        }
                    }
                }

                if !((is_ep && area >= 2.0) || area > 6.0) {
                    continue;
                }
                if avg_area > 0.0 && area < avg_area * 2.0 {
                    continue;
                }

                let Some(net_id) = self.pads[idx].net else {
                    continue;
                };
                if !is_ep {
                    let is_power_or_gnd = self
                        .net(net_id)
                        .is_some_and(|n| is_power_or_ground_net_name(&n.name));
                    if !is_power_or_gnd {
                        continue;
                    }
                }
                flags[idx] = true;
            }
        }

        flags
    }

    /// Centralized via-in-pad legality seam consumed uniformly by DRC, pours, and both routers.
    ///
    /// Returns `true` iff placing a same-net via inside `pad` is permitted under
    /// [`DesignRules::via_in_pad`] without a `PolicyDisallowed` error. Always returns `false`
    /// for drilled pads (which are governed by **Drill Overlap** / **Hole-to-Hole Clearance**).
    /// When `via` is `None` (routers/pours checking a prospective default via), resolves
    /// [`DesignRules::via_protection`]; when `Some(v)`, resolves `v.effective_protection(...)`.
    #[inline]
    #[must_use]
    pub fn allows_via_in_pad(
        &self,
        pad: &Pad,
        is_exposed_thermal: bool,
        via: Option<&Via>,
    ) -> bool {
        if !pad.is_smd() {
            return false;
        }
        match self.rules.via_in_pad {
            ViaInPadPolicy::Disallow => false,
            ViaInPadPolicy::ThermalPadsOnly => is_exposed_thermal,
            ViaInPadPolicy::AllowFilledAndCapped => {
                if is_exposed_thermal {
                    true
                } else {
                    let prot = via.map_or(self.rules.via_protection, |v| {
                        v.effective_protection(self.rules.via_protection)
                    });
                    prot.is_filled_and_capped()
                }
            }
            ViaInPadPolicy::AllowAll => true,
        }
    }
}

/// Nominal `width * height` area in mm² matching `/kicad`'s `_find_thermal_pads`.
fn pad_nominal_area_mm2(shape: &PadShape) -> f64 {
    match shape {
        PadShape::Circle { diameter } => {
            let d = diameter.as_mm();
            d * d
        }
        PadShape::Rect { width, height }
        | PadShape::Oval { width, height }
        | PadShape::RoundRect { width, height, .. } => width.as_mm() * height.as_mm(),
        PadShape::Polygons(polys) => polys
            .iter()
            .map(|p| (p.twice_signed_area_i128().unsigned_abs() as f64) * 0.5e-12)
            .sum(),
    }
}

/// Matches `/kicad`'s `_find_thermal_pads` ground/power net name classification.
fn is_power_or_ground_net_name(name: &str) -> bool {
    let trimmed = name
        .trim()
        .trim_start_matches('/')
        .trim_start_matches('~')
        .trim_matches(|c| matches!(c, '{' | '}'));
    let upper = trimmed.to_ascii_uppercase();
    matches!(
        upper.as_str(),
        "GND"
            | "VSS"
            | "AGND"
            | "DGND"
            | "PGND"
            | "VCC"
            | "VDD"
            | "AVCC"
            | "AVDD"
            | "DVCC"
            | "DVDD"
            | "VBUS"
    ) || upper.starts_with('+')
        || upper.starts_with("V+")
        || upper.contains("GND")
        || upper.contains("VCC")
        || upper.contains("VDD")
}
