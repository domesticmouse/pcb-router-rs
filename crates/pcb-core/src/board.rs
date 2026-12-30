mod builder;
mod types;
mod validate;

#[cfg(test)]
mod tests;

pub use builder::BoardBuilder;
pub use types::{
    DesignRules, IslandRemoval, Keepout, KeepoutRestrictions, Layer, LayerRole, LayerSet, Net, Pad,
    PadConnection, PadShape, ZoneOutline,
};
pub use validate::BoardValidationError;

use crate::geom::{Point, Polygon, Rect};
use crate::ids::{LayerId, NetId};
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
    /// Copper **Zone Outlines** defined on the board (e.g., GND/power pours).
    pub zones: Vec<ZoneOutline>,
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
        true
    }

    /// Effective **Routing Target** trace width for a net (per-net override or global default).
    pub fn effective_trace_width(&self, id: NetId) -> Nm {
        self.net(id)
            .and_then(|n| n.trace_width)
            .unwrap_or(self.rules.trace_width)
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
}
