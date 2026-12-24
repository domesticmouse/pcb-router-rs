use std::fmt;

use crate::geom::{Point, Polygon, Rect};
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

/// Pad copper geometry (centered on `Pad::position`, in pad-local unrotated coordinates).
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum PadShape {
    Circle {
        diameter: Nm,
    },
    Rect {
        width: Nm,
        height: Nm,
    },
    /// Stadium / oblong / capsule shape inscribed in `width x height`.
    Oval {
        width: Nm,
        height: Nm,
    },
    /// Rectangle with rounded corners of radius `corner_radius`.
    RoundRect {
        width: Nm,
        height: Nm,
        corner_radius: Nm,
    },
}

impl PadShape {
    /// Unrotated bounding rectangle centered on `pos`.
    pub fn bbox(&self, pos: Point) -> Rect {
        match *self {
            Self::Circle { diameter } => Rect::from_center_size(pos, diameter, diameter),
            Self::Rect { width, height }
            | Self::Oval { width, height }
            | Self::RoundRect { width, height, .. } => Rect::from_center_size(pos, width, height),
        }
    }

    /// Rotated axis-aligned bounding rectangle centered on `pos` for CCW `rotation_mdeg`.
    pub fn rotated_bbox(&self, pos: Point, rotation_mdeg: i32) -> Rect {
        if rotation_mdeg % 360_000 == 0 {
            return self.bbox(pos);
        }
        match *self {
            Self::Circle { diameter } => Rect::from_center_size(pos, diameter, diameter),
            Self::Rect { width, height }
            | Self::Oval { width, height }
            | Self::RoundRect { width, height, .. } => {
                let rad = (rotation_mdeg as f64 / 1000.0).to_radians();
                let c = rad.cos().abs();
                let s = rad.sin().abs();
                let w = width.0 as f64;
                let h = height.0 as f64;
                let rw = Nm((w * c + h * s).ceil() as i64);
                let rh = Nm((w * s + h * c).ceil() as i64);
                Rect::from_center_size(pos, rw, rh)
            }
        }
    }

    /// Approximate outer radius (used for fast bounding checks).
    pub fn bounding_radius_nm(&self) -> f64 {
        match *self {
            Self::Circle { diameter } => diameter.half_f64(),
            Self::Rect { width, height }
            | Self::Oval { width, height }
            | Self::RoundRect { width, height, .. } => {
                let hw = width.half_f64();
                let hh = height.half_f64();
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
    /// Pad orientation in millidegrees CCW in mathematical (+Y up) coordinates,
    /// normalized to `[0, 360_000)`.
    pub rotation_mdeg: i32,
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

    /// Pad orientation in degrees CCW (math +Y up).
    #[inline]
    pub fn rotation_deg(&self) -> f64 {
        self.rotation_mdeg as f64 / 1000.0
    }

    /// Pad orientation in radians CCW (math +Y up).
    #[inline]
    pub fn rotation_rad(&self) -> f64 {
        self.rotation_deg().to_radians()
    }

    /// Axis-aligned bounding rectangle accounting for pad rotation.
    #[inline]
    pub fn bbox(&self) -> Rect {
        self.shape.rotated_bbox(self.position, self.rotation_mdeg)
    }
}

/// A routing keepout / obstacle region.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Keepout {
    pub name: String,
    /// Bounding rectangle (exact region when `polygon` is `None`).
    pub rect: Rect,
    /// Optional exact polygon boundary for non-rectangular keepout zones.
    pub polygon: Option<Polygon>,
    pub layers: LayerSet,
}

/// A copper pour / plane zone definition on a board (unfilled outline + rules).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ZoneOutline {
    pub net: NetId,
    pub layer: LayerId,
    pub outline: Polygon,
    pub clearance: Nm,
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
    /// Axis-aligned bounding box of the board outline.
    pub outline: Rect,
    /// Exact outer boundary polygon when the board is non-rectangular (`Edge.Cuts`).
    /// When `None`, the outer boundary is the exact rectangle `outline`.
    pub outline_polygon: Option<Polygon>,
    /// Interior board cutouts / slots on `Edge.Cuts`.
    pub cutouts: Vec<Polygon>,
    pub layers: Vec<Layer>,
    pub nets: Vec<Net>,
    pub pads: Vec<Pad>,
    pub keepouts: Vec<Keepout>,
    /// Copper zone outlines defined on the board (e.g., GND/power pours).
    pub zones: Vec<ZoneOutline>,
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
///
/// # Examples
///
/// ```
/// use pcb_core::{BoardBuilder, LayerId, Nm, Point, Rect};
///
/// let mut builder = BoardBuilder::new("minimal", Rect::from_mm(0.0, 0.0, 20.0, 10.0));
/// let sig = builder.add_net("SIG1");
/// builder.add_smd_circle_pad(
///     "U1.1",
///     Point::mm(4.0, 5.0),
///     Nm::from_mm(1.0),
///     LayerId::TOP,
///     Some(sig),
/// );
/// builder.add_smd_circle_pad(
///     "U2.1",
///     Point::mm(16.0, 5.0),
///     Nm::from_mm(1.0),
///     LayerId::TOP,
///     Some(sig),
/// );
///
/// let board = builder.build();
/// assert_eq!(board.layer_count(), 2);
/// assert!(board.validate().is_ok());
/// ```
#[derive(Clone, Debug)]
pub struct BoardBuilder {
    name: String,
    outline: Rect,
    outline_polygon: Option<Polygon>,
    cutouts: Vec<Polygon>,
    layers: Vec<Layer>,
    nets: Vec<Net>,
    pads: Vec<Pad>,
    keepouts: Vec<Keepout>,
    zones: Vec<ZoneOutline>,
    rules: DesignRules,
}

impl BoardBuilder {
    pub fn new(name: impl Into<String>, outline: Rect) -> Self {
        Self {
            name: name.into(),
            outline,
            outline_polygon: None,
            cutouts: Vec::new(),
            layers: vec![
                Layer::new(LayerId::TOP, "F.Cu"),
                Layer::new(LayerId::BOTTOM, "B.Cu"),
            ],
            nets: Vec::new(),
            pads: Vec::new(),
            keepouts: Vec::new(),
            zones: Vec::new(),
            rules: DesignRules::default(),
        }
    }

    /// Set a non-rectangular outer board boundary polygon (updates `outline` to its bounding box).
    pub fn outline_polygon(mut self, poly: Polygon) -> Self {
        if let Some(bbox) = poly.bbox() {
            self.outline = bbox;
        }
        self.outline_polygon = Some(poly);
        self
    }

    /// Add an interior board cutout polygon.
    pub fn add_cutout(&mut self, poly: Polygon) {
        self.cutouts.push(poly);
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

    /// Replace the copper layer stackup with explicit `Layer` definitions.
    pub fn custom_layers(mut self, layers: Vec<Layer>) -> Self {
        self.layers = layers;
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

    /// Add a pad with full geometry, rotation, layers, and optional drill.
    #[expect(clippy::too_many_arguments)]
    pub fn add_pad(
        &mut self,
        name: impl Into<String>,
        position: Point,
        shape: PadShape,
        rotation_mdeg: i32,
        layers: LayerSet,
        net: Option<NetId>,
        drill: Option<Nm>,
    ) -> PadId {
        let id = PadId(self.pads.len() as u32 + 1);
        self.pads.push(Pad {
            id,
            name: name.into(),
            position,
            shape,
            rotation_mdeg: rotation_mdeg.rem_euclid(360_000),
            layers,
            net,
            drill,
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
        self.add_pad(
            name,
            position,
            PadShape::Circle { diameter },
            0,
            LayerSet::Single(layer),
            net,
            None,
        )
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
        self.add_pad(
            name,
            position,
            PadShape::Rect { width, height },
            0,
            LayerSet::Single(layer),
            net,
            None,
        )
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
        self.add_pad(
            name,
            position,
            PadShape::Circle { diameter },
            0,
            LayerSet::All,
            net,
            Some(drill),
        )
    }

    /// Add a rectangular keepout zone.
    pub fn add_keepout(&mut self, name: impl Into<String>, rect: Rect, layers: LayerSet) {
        self.keepouts.push(Keepout {
            name: name.into(),
            rect,
            polygon: None,
            layers,
        });
    }

    /// Add a polygonal keepout zone.
    pub fn add_polygon_keepout(
        &mut self,
        name: impl Into<String>,
        poly: Polygon,
        layers: LayerSet,
    ) {
        if let Some(rect) = poly.bbox() {
            let polygon = if poly.is_axis_aligned_rect(1_000).is_some() {
                None
            } else {
                Some(poly)
            };
            self.keepouts.push(Keepout {
                name: name.into(),
                rect,
                polygon,
                layers,
            });
        }
    }

    /// Add a copper zone outline definition.
    pub fn add_zone(&mut self, net: NetId, layer: LayerId, outline: Polygon, clearance: Nm) {
        self.zones.push(ZoneOutline {
            net,
            layer,
            outline,
            clearance,
        });
    }

    pub fn build(self) -> Board {
        Board {
            name: self.name,
            outline: self.outline,
            outline_polygon: self.outline_polygon,
            cutouts: self.cutouts,
            layers: self.layers,
            nets: self.nets,
            pads: self.pads,
            keepouts: self.keepouts,
            zones: self.zones,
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
