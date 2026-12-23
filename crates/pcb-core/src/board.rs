use std::fmt;

use crate::geom::{Point, Rect};
use crate::ids::{LayerId, NetId, PadId};
use crate::units::Nm;

/// Copper layer definition.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Layer {
    pub id: LayerId,
    pub name: String,
}

impl Layer {
    pub fn new(id: LayerId, name: impl Into<String>) -> Self {
        Self {
            id,
            name: name.into(),
        }
    }
}

/// Set of copper layers occupied by a pad or keepout.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum LayerSet {
    Single(LayerId),
    All,
    Some(Vec<LayerId>),
}

impl LayerSet {
    pub fn contains(&self, layer: LayerId) -> bool {
        match self {
            Self::Single(l) => *l == layer,
            Self::All => true,
            Self::Some(layers) => layers.contains(&layer),
        }
    }

    pub fn intersects(&self, other: &Self, all_layers: &[Layer]) -> bool {
        all_layers
            .iter()
            .any(|l| self.contains(l.id) && other.contains(l.id))
    }
}

/// Electrical net with optional per-net rule overrides.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Net {
    pub id: NetId,
    pub name: String,
    pub trace_width: Option<Nm>,
    pub clearance: Option<Nm>,
}

impl Net {
    pub fn new(id: NetId, name: impl Into<String>) -> Self {
        Self {
            id,
            name: name.into(),
            trace_width: None,
            clearance: None,
        }
    }
}

/// Pad copper geometry (centered on `Pad::position`).
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum PadShape {
    Circle { diameter: Nm },
    Rect { width: Nm, height: Nm },
}

impl PadShape {
    /// Bounding rectangle centered on `pos`.
    pub fn bbox(&self, pos: Point) -> Rect {
        match *self {
            Self::Circle { diameter } => Rect::from_center_size(pos, diameter, diameter),
            Self::Rect { width, height } => Rect::from_center_size(pos, width, height),
        }
    }

    /// Approximate outer radius (used for fast bounding checks).
    pub fn bounding_radius_nm(&self) -> f64 {
        match *self {
            Self::Circle { diameter } => diameter.0 as f64 / 2.0,
            Self::Rect { width, height } => {
                let hw = width.0 as f64 / 2.0;
                let hh = height.0 as f64 / 2.0;
                (hw * hw + hh * hh).sqrt()
            }
        }
    }
}

/// A component pad (SMD or through-hole) on the board.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Pad {
    pub id: PadId,
    pub name: String,
    pub position: Point,
    pub shape: PadShape,
    pub layers: LayerSet,
    pub net: Option<NetId>,
    pub drill: Option<Nm>,
}

impl Pad {
    /// Returns `true` for surface-mount pads (pads without a plated drill hole).
    #[inline]
    pub fn is_smd(&self) -> bool {
        self.drill.is_none()
    }
}

/// A routing keepout / obstacle region.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Keepout {
    pub name: String,
    pub rect: Rect,
    pub layers: LayerSet,
}

/// Global PCB manufacturing / routing design rules.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct DesignRules {
    pub trace_width: Nm,
    pub clearance: Nm,
    pub via_diameter: Nm,
    pub via_drill: Nm,
    pub edge_clearance: Nm,
    /// When `false` (default), vias may not overlap same-net SMD pad copper
    /// (enforces dog-bone fanout instead of via-in-pad).
    pub allow_via_in_pad: bool,
}

impl Default for DesignRules {
    fn default() -> Self {
        Self {
            trace_width: Nm::from_um(250),    // 0.25 mm
            clearance: Nm::from_um(200),      // 0.20 mm
            via_diameter: Nm::from_um(600),   // 0.60 mm
            via_drill: Nm::from_um(300),      // 0.30 mm
            edge_clearance: Nm::from_um(500), // 0.50 mm
            allow_via_in_pad: false,
        }
    }
}

/// Validation failure for a `Board` definition.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BoardValidationError(pub String);

impl fmt::Display for BoardValidationError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "invalid board: {}", self.0)
    }
}

impl std::error::Error for BoardValidationError {}

/// Immutable PCB input description passed into any `Router`.
///
/// Designed as a self-contained, owned, `Send + Sync` value type with no
/// internal lifetimes so it maps cleanly across FFI boundaries (such as PyO3).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Board {
    pub name: String,
    pub outline: Rect,
    pub layers: Vec<Layer>,
    pub nets: Vec<Net>,
    pub pads: Vec<Pad>,
    pub keepouts: Vec<Keepout>,
    pub rules: DesignRules,
}

impl Board {
    /// Start building a board with the given name and outline rectangle.
    pub fn builder(name: impl Into<String>, outline: Rect) -> BoardBuilder {
        BoardBuilder::new(name, outline)
    }

    #[inline]
    pub fn layer_count(&self) -> usize {
        self.layers.len()
    }

    pub fn net(&self, id: NetId) -> Option<&Net> {
        self.nets.iter().find(|n| n.id == id)
    }

    pub fn pads_on_net(&self, id: NetId) -> impl Iterator<Item = &Pad> {
        self.pads.iter().filter(move |p| p.net == Some(id))
    }

    /// Effective trace width for a net (per-net override or global default).
    pub fn effective_trace_width(&self, id: NetId) -> Nm {
        self.net(id)
            .and_then(|n| n.trace_width)
            .unwrap_or(self.rules.trace_width)
    }

    /// Effective clearance between two nets (maximum of global and per-net rules).
    pub fn effective_clearance(&self, a: Option<NetId>, b: Option<NetId>) -> Nm {
        let mut c = self.rules.clearance;
        if let Some(id) = a
            && let Some(nc) = self.net(id).and_then(|n| n.clearance)
        {
            c = c.max(nc);
        }
        if let Some(id) = b
            && let Some(nc) = self.net(id).and_then(|n| n.clearance)
        {
            c = c.max(nc);
        }
        c
    }

    /// Validate structural invariants on the board before routing.
    pub fn validate(&self) -> Result<(), BoardValidationError> {
        if self.layers.is_empty() {
            return Err(BoardValidationError(
                "board must have at least one copper layer".into(),
            ));
        }
        if self.outline.width() <= Nm::ZERO || self.outline.height() <= Nm::ZERO {
            return Err(BoardValidationError(
                "board outline must have positive width and height".into(),
            ));
        }
        if self.rules.trace_width <= Nm::ZERO {
            return Err(BoardValidationError(
                "design rule trace_width must be positive".into(),
            ));
        }
        if self.rules.clearance < Nm::ZERO {
            return Err(BoardValidationError(
                "design rule clearance must be non-negative".into(),
            ));
        }
        if self.rules.via_diameter <= Nm::ZERO || self.rules.via_drill <= Nm::ZERO {
            return Err(BoardValidationError(
                "via diameter and drill must be positive".into(),
            ));
        }
        if self.rules.via_drill >= self.rules.via_diameter {
            return Err(BoardValidationError(
                "via drill must be strictly smaller than via diameter".into(),
            ));
        }
        for pad in &self.pads {
            if let Some(net_id) = pad.net
                && self.net(net_id).is_none()
            {
                return Err(BoardValidationError(format!(
                    "pad {} references unknown net {}",
                    pad.name, net_id
                )));
            }
            if !self.outline.contains_point(pad.position) {
                return Err(BoardValidationError(format!(
                    "pad {} lies outside board outline",
                    pad.name
                )));
            }
        }
        Ok(())
    }
}

/// Fluent builder for constructing synthetic or programmatic `Board` fixtures.
#[derive(Clone, Debug)]
pub struct BoardBuilder {
    name: String,
    outline: Rect,
    layers: Vec<Layer>,
    nets: Vec<Net>,
    pads: Vec<Pad>,
    keepouts: Vec<Keepout>,
    rules: DesignRules,
}

impl BoardBuilder {
    pub fn new(name: impl Into<String>, outline: Rect) -> Self {
        Self {
            name: name.into(),
            outline,
            layers: vec![
                Layer::new(LayerId::TOP, "F.Cu"),
                Layer::new(LayerId::BOTTOM, "B.Cu"),
            ],
            nets: Vec::new(),
            pads: Vec::new(),
            keepouts: Vec::new(),
            rules: DesignRules::default(),
        }
    }

    /// Replace the default 2-layer stackup with a custom layer count.
    pub fn layers(mut self, count: u8) -> Self {
        self.layers = (0..count)
            .map(|i| {
                let name = match i {
                    0 => "F.Cu".to_string(),
                    n if n + 1 == count => "B.Cu".to_string(),
                    n => format!("In{n}.Cu"),
                };
                Layer::new(LayerId(i), name)
            })
            .collect();
        self
    }

    pub fn rules(mut self, rules: DesignRules) -> Self {
        self.rules = rules;
        self
    }

    /// Add a named net and return its assigned `NetId`.
    pub fn add_net(&mut self, name: impl Into<String>) -> NetId {
        let id = NetId(self.nets.len() as u32 + 1);
        self.nets.push(Net::new(id, name));
        id
    }

    /// Add a net with explicit width/clearance overrides.
    pub fn add_net_with_rules(
        &mut self,
        name: impl Into<String>,
        trace_width: Option<Nm>,
        clearance: Option<Nm>,
    ) -> NetId {
        let id = NetId(self.nets.len() as u32 + 1);
        self.nets.push(Net {
            id,
            name: name.into(),
            trace_width,
            clearance,
        });
        id
    }

    /// Add an SMD circular pad on a single layer.
    pub fn add_smd_circle_pad(
        &mut self,
        name: impl Into<String>,
        position: Point,
        diameter: Nm,
        layer: LayerId,
        net: Option<NetId>,
    ) -> PadId {
        let id = PadId(self.pads.len() as u32 + 1);
        self.pads.push(Pad {
            id,
            name: name.into(),
            position,
            shape: PadShape::Circle { diameter },
            layers: LayerSet::Single(layer),
            net,
            drill: None,
        });
        id
    }

    /// Add an SMD rectangular pad on a single layer.
    pub fn add_smd_rect_pad(
        &mut self,
        name: impl Into<String>,
        position: Point,
        width: Nm,
        height: Nm,
        layer: LayerId,
        net: Option<NetId>,
    ) -> PadId {
        let id = PadId(self.pads.len() as u32 + 1);
        self.pads.push(Pad {
            id,
            name: name.into(),
            position,
            shape: PadShape::Rect { width, height },
            layers: LayerSet::Single(layer),
            net,
            drill: None,
        });
        id
    }

    /// Add a through-hole circular pad spanning all copper layers.
    pub fn add_tht_pad(
        &mut self,
        name: impl Into<String>,
        position: Point,
        diameter: Nm,
        drill: Nm,
        net: Option<NetId>,
    ) -> PadId {
        let id = PadId(self.pads.len() as u32 + 1);
        self.pads.push(Pad {
            id,
            name: name.into(),
            position,
            shape: PadShape::Circle { diameter },
            layers: LayerSet::All,
            net,
            drill: Some(drill),
        });
        id
    }

    /// Add a rectangular keepout zone.
    pub fn add_keepout(&mut self, name: impl Into<String>, rect: Rect, layers: LayerSet) {
        self.keepouts.push(Keepout {
            name: name.into(),
            rect,
            layers,
        });
    }

    pub fn build(self) -> Board {
        Board {
            name: self.name,
            outline: self.outline,
            layers: self.layers,
            nets: self.nets,
            pads: self.pads,
            keepouts: self.keepouts,
            rules: self.rules,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn builder_creates_valid_board() {
        let mut b = Board::builder("sample", Rect::from_mm(0.0, 0.0, 20.0, 10.0));
        let n1 = b.add_net("SIG1");
        b.add_smd_circle_pad(
            "U1.1",
            Point::mm(2.0, 5.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(n1),
        );
        b.add_smd_circle_pad(
            "U2.1",
            Point::mm(18.0, 5.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(n1),
        );
        let board = b.build();
        assert_eq!(board.layer_count(), 2);
        assert_eq!(board.pads_on_net(n1).count(), 2);
        assert!(board.validate().is_ok());
    }

    #[test]
    fn validation_catches_out_of_bounds_pad() {
        let mut b = Board::builder("bad", Rect::from_mm(0.0, 0.0, 10.0, 10.0));
        let n1 = b.add_net("SIG1");
        b.add_smd_circle_pad(
            "P1",
            Point::mm(15.0, 5.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(n1),
        );
        assert!(b.build().validate().is_err());
    }
}
