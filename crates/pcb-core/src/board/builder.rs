use super::{
    Board, CopperGraphic, DesignRules, DiffPair, DrillShape, Keepout, KeepoutRestrictions, Layer,
    LayerSet, LengthRule, Net, Pad, PadMaskSides, PadProperty, PadShape, SkewRule, ZoneOutline,
};
use crate::geom::{Point, Polygon, Rect};
use crate::ids::{DiffPairId, LayerId, NetId, PadId};
use crate::units::Nm;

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
    stackup_dielectrics: Vec<Nm>,
    board_thickness: Option<Nm>,
    nets: Vec<Net>,
    pads: Vec<Pad>,
    keepouts: Vec<Keepout>,
    copper_graphics: Vec<CopperGraphic>,
    zones: Vec<ZoneOutline>,
    diff_pairs: Vec<DiffPair>,
    length_rules: Vec<LengthRule>,
    skew_rules: Vec<SkewRule>,
    rules: DesignRules,
}

impl BoardBuilder {
    /// Create a new 2-layer board builder with the given name and **Board Outline** rectangle.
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
            stackup_dielectrics: Vec::new(),
            board_thickness: None,
            nets: Vec::new(),
            pads: Vec::new(),
            keepouts: Vec::new(),
            copper_graphics: Vec::new(),
            zones: Vec::new(),
            diff_pairs: Vec::new(),
            length_rules: Vec::new(),
            skew_rules: Vec::new(),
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

    /// Set inter-layer dielectric thicknesses between adjacent copper layers.
    pub fn stackup_dielectrics(mut self, dielectrics: Vec<Nm>) -> Self {
        self.stackup_dielectrics = dielectrics;
        self
    }

    /// Set nominal overall board thickness.
    pub fn board_thickness(mut self, thickness: Nm) -> Self {
        self.board_thickness = Some(thickness);
        self
    }

    /// Set the global [`DesignRules`] for this board.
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
            min_trace_width: None,
            clearance,
            via_diameter: None,
            via_drill: None,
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
        drill: Option<DrillShape>,
    ) -> PadId {
        self.add_pad_with_offset(
            name,
            position,
            Point::ORIGIN,
            shape,
            rotation_mdeg,
            layers,
            net,
            drill,
        )
    }

    /// Add a pad with full geometry, pad-local copper offset, rotation, layers, and optional drill.
    #[expect(clippy::too_many_arguments)]
    pub fn add_pad_with_offset(
        &mut self,
        name: impl Into<String>,
        position: Point,
        copper_offset: Point,
        shape: PadShape,
        rotation_mdeg: i32,
        layers: LayerSet,
        net: Option<NetId>,
        drill: Option<DrillShape>,
    ) -> PadId {
        let id = PadId(self.pads.len() as u32 + 1);
        self.pads.push(Pad {
            id,
            name: name.into(),
            identity: None,
            property: PadProperty::None,
            mask_layers: PadMaskSides::default(),
            position,
            copper_offset,
            shape,
            rotation_mdeg: rotation_mdeg.rem_euclid(360_000),
            layers,
            net,
            drill,
            zone_connect: None,
            clearance: None,
            die_length: Nm::ZERO,
            remove_unused_layers: false,
            keep_end_layers: false,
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
            Some(DrillShape::Circle(drill)),
        )
    }

    /// Add a rectangular keepout disallowing tracks, vias, and copper pours.
    pub fn add_keepout(&mut self, name: impl Into<String>, rect: Rect, layers: LayerSet) {
        self.add_keepout_with_restrictions(name, rect, layers, KeepoutRestrictions::ALL);
    }

    /// Add a rectangular keepout with explicit per-feature restriction flags.
    pub fn add_keepout_with_restrictions(
        &mut self,
        name: impl Into<String>,
        rect: Rect,
        layers: LayerSet,
        restrictions: KeepoutRestrictions,
    ) {
        self.keepouts.push(Keepout {
            name: name.into(),
            rect,
            polygon: None,
            layers,
            restrictions,
        });
    }

    /// Add a polygonal keepout disallowing tracks, vias, and copper pours.
    pub fn add_polygon_keepout(
        &mut self,
        name: impl Into<String>,
        poly: Polygon,
        layers: LayerSet,
    ) {
        self.add_polygon_keepout_with_restrictions(name, poly, layers, KeepoutRestrictions::ALL);
    }

    /// Add a polygonal keepout with explicit per-feature restriction flags.
    pub fn add_polygon_keepout_with_restrictions(
        &mut self,
        name: impl Into<String>,
        poly: Polygon,
        layers: LayerSet,
        restrictions: KeepoutRestrictions,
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
                restrictions,
            });
        }
    }

    /// Add a fixed, netless **Copper Graphic** primitive on a copper layer.
    pub fn add_copper_graphic(&mut self, graphic: CopperGraphic) {
        self.copper_graphics.push(graphic);
    }

    /// Add a stroked line-segment **Copper Graphic** on `layer`.
    pub fn add_copper_graphic_segment(
        &mut self,
        layer: LayerId,
        start: Point,
        end: Point,
        width: Nm,
    ) {
        self.copper_graphics
            .push(CopperGraphic::segment(layer, start, end, width));
    }

    /// Add a solid filled polygon **Copper Graphic** on `layer`.
    pub fn add_copper_graphic_polygon(&mut self, layer: LayerId, polygon: Polygon) {
        self.copper_graphics
            .push(CopperGraphic::polygon(layer, polygon));
    }

    /// Add a copper zone outline definition with KiCad-defaulted pour rules.
    pub fn add_zone(&mut self, net: NetId, layer: LayerId, outline: Polygon, clearance: Nm) {
        self.zones
            .push(ZoneOutline::new(net, layer, outline, clearance));
    }

    /// Add a fully configured copper **Zone Outline** definition.
    pub fn add_zone_outline(&mut self, zone: ZoneOutline) {
        self.zones.push(zone);
    }

    /// Add a **Differential Pair** definition, returning its assigned [`DiffPairId`].
    pub fn add_diff_pair(&mut self, mut pair: DiffPair) -> DiffPairId {
        let id = DiffPairId(self.diff_pairs.len() as u32 + 1);
        pair.id = id;
        self.diff_pairs.push(pair);
        id
    }

    /// Add a **Effective Net Length** rule.
    pub fn add_length_rule(&mut self, rule: LengthRule) {
        self.length_rules.push(rule);
    }

    /// Add an **Intra-Pair Skew** or **Group Skew** rule.
    pub fn add_skew_rule(&mut self, rule: SkewRule) {
        self.skew_rules.push(rule);
    }

    /// Consume this builder and produce the finished [`Board`].
    pub fn build(self) -> Board {
        Board {
            name: self.name,
            outline: self.outline,
            outline_polygon: self.outline_polygon,
            cutouts: self.cutouts,
            layers: self.layers,
            stackup_dielectrics: self.stackup_dielectrics,
            board_thickness: self.board_thickness,
            nets: self.nets,
            pads: self.pads,
            keepouts: self.keepouts,
            copper_graphics: self.copper_graphics,
            zones: self.zones,
            teardrop_pads: Vec::new(),
            diff_pairs: self.diff_pairs,
            length_rules: self.length_rules,
            skew_rules: self.skew_rules,
            rules: self.rules,
        }
    }
}
