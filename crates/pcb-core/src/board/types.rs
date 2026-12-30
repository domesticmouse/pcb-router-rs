use crate::geom::{Point, Polygon, Rect};
use crate::ids::{LayerId, NetId, PadId};
use crate::units::Nm;

/// Advisory copper **Layer Role** declared in the board stackup (KiCad `(layers ...)` metadata).
///
/// Routing engines may combine [`LayerRole::Power`] with a layer's declared **Zone Outlines**
/// (and engine-specific policy overrides) to distinguish dedicated **Copper Planes** from
/// split power pours without coupling routing policy into the core board schema.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Hash)]
pub enum LayerRole {
    /// General signal routing layer (default).
    #[default]
    Signal,
    /// Power or ground plane layer (**Power Layer**).
    Power,
    /// Combined signal and power/ground layer.
    Mixed,
    /// Jumper layer (typically single-layer boards).
    Jumper,
}

/// Copper layer definition.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Layer {
    /// Stackup layer identifier (ordered top-to-bottom).
    pub id: LayerId,
    /// Human-readable layer name (e.g., `"F.Cu"`, `"In1.Cu"`, `"B.Cu"`).
    pub name: String,
    /// Advisory **Layer Role** (defaults to [`LayerRole::Signal`]).
    pub role: LayerRole,
}

impl Layer {
    /// Construct a copper layer with the given identifier, name, and default [`LayerRole::Signal`].
    pub fn new(id: LayerId, name: impl Into<String>) -> Self {
        Self {
            id,
            name: name.into(),
            role: LayerRole::Signal,
        }
    }

    /// Construct a copper layer with the given identifier, name, and advisory [`LayerRole`].
    pub fn with_role(id: LayerId, name: impl Into<String>, role: LayerRole) -> Self {
        Self {
            id,
            name: name.into(),
            role,
        }
    }
}

/// Set of copper layers occupied by a pad or keepout.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum LayerSet {
    /// Present on a single copper layer.
    Single(LayerId),
    /// Present on every copper layer in the board stackup.
    All,
    /// Present on an explicit non-empty list of copper layers.
    Some(Vec<LayerId>),
}

impl LayerSet {
    /// Returns `true` if this layer set includes `layer`.
    pub fn contains(&self, layer: LayerId) -> bool {
        match self {
            Self::Single(l) => *l == layer,
            Self::All => true,
            Self::Some(layers) => layers.contains(&layer),
        }
    }

    /// Returns `true` if `self` and `other` share at least one copper layer in `all_layers`.
    pub fn intersects(&self, other: &Self, all_layers: &[Layer]) -> bool {
        all_layers
            .iter()
            .any(|l| self.contains(l.id) && other.contains(l.id))
    }
}

/// Electrical net with optional per-net rule overrides.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Net {
    /// Unique net identifier on the board.
    pub id: NetId,
    /// Human-readable net name (e.g., `"GND"`, `"VCC"`, `"USB_D+"`).
    pub name: String,
    /// Preferred **Routing Target** trace width for this net.
    pub trace_width: Option<Nm>,
    /// Optional per-net **DRC Floor** minimum trace width.
    pub min_trace_width: Option<Nm>,
    /// Per-net **Edge-to-Edge Clearance** requirement.
    pub clearance: Option<Nm>,
}

impl Net {
    /// Construct a net with no per-net rule overrides.
    pub fn new(id: NetId, name: impl Into<String>) -> Self {
        Self {
            id,
            name: name.into(),
            trace_width: None,
            min_trace_width: None,
            clearance: None,
        }
    }
}

/// Pad copper geometry (centered on `Pad::position`, in pad-local unrotated coordinates).
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum PadShape {
    /// Circular pad with outer copper `diameter`.
    Circle {
        /// Outer copper diameter.
        diameter: Nm,
    },
    /// Axis-aligned rectangular pad of size `width x height`.
    Rect {
        /// Pad width along the local X axis.
        width: Nm,
        /// Pad height along the local Y axis.
        height: Nm,
    },
    /// Stadium / oblong / capsule shape inscribed in `width x height`.
    Oval {
        /// Overall capsule width along the local X axis.
        width: Nm,
        /// Overall capsule height along the local Y axis.
        height: Nm,
    },
    /// Rectangle with rounded corners of radius `corner_radius`.
    RoundRect {
        /// Overall rectangle width along the local X axis.
        width: Nm,
        /// Overall rectangle height along the local Y axis.
        height: Nm,
        /// Corner fillet radius (`0 <= corner_radius <= min(width, height) / 2`).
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
        let norm = rotation_mdeg.rem_euclid(360_000);
        if norm == 0 || norm == 180_000 {
            return self.bbox(pos);
        }
        match *self {
            Self::Circle { diameter } => Rect::from_center_size(pos, diameter, diameter),
            Self::Rect { width, height }
            | Self::Oval { width, height }
            | Self::RoundRect { width, height, .. } => {
                if norm == 90_000 || norm == 270_000 {
                    return Rect::from_center_size(pos, height, width);
                }
                let rad = (norm as f64 / 1000.0).to_radians();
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

    /// Largest unrotated copper dimension (`diameter` for circles, `max(width, height)` otherwise).
    #[inline]
    pub fn max_extent(&self) -> Nm {
        match *self {
            Self::Circle { diameter } => diameter,
            Self::Rect { width, height }
            | Self::Oval { width, height }
            | Self::RoundRect { width, height, .. } => width.max(height),
        }
    }

    /// Smallest unrotated copper dimension (`diameter` for circles, `min(width, height)` otherwise).
    #[inline]
    pub fn min_extent(&self) -> Nm {
        match *self {
            Self::Circle { diameter } => diameter,
            Self::Rect { width, height }
            | Self::Oval { width, height }
            | Self::RoundRect { width, height, .. } => width.min(height),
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

/// A component pad (**Surface-Mount Pad (SMD)**, **Through-Hole Pad (THT)**, or **Non-Plated Through-Hole (NPTH)**) on the board.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Pad {
    /// Unique pad identifier on the board.
    pub id: PadId,
    /// Human-readable pad reference (e.g., `"U1.1"`).
    pub name: String,
    /// Center position of the pad in board coordinates.
    pub position: Point,
    /// Unrotated pad copper geometry.
    pub shape: PadShape,
    /// Pad orientation in millidegrees CCW in mathematical (+Y up) coordinates,
    /// normalized to `[0, 360_000)`.
    pub rotation_mdeg: i32,
    /// Copper layers on which this pad's copper is present.
    pub layers: LayerSet,
    /// Assigned electrical net (`None` for unconnected pads and **Non-Plated Through-Holes (NPTH)**).
    pub net: Option<NetId>,
    /// Optional drill hole diameter (`Some` for THT/NPTH pads, `None` for SMD pads).
    pub drill: Option<Nm>,
    /// Optional per-pad **Zone Outline** connection override (flattened from pad/footprint
    /// `(zone_connect ...)` in KiCad; `None` inherits the zone's `pad_connection`).
    pub zone_connect: Option<PadConnection>,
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

/// Independent per-feature restriction flags for a [`Keepout`].
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct KeepoutRestrictions {
    /// Disallow copper tracks and **Teardrops** inside the keepout.
    pub tracks: bool,
    /// Disallow vias whose **Via Span** overlaps the keepout's layers.
    pub vias: bool,
    /// Disallow poured **Filled Copper Zones** inside the keepout.
    pub copper_pours: bool,
}

impl KeepoutRestrictions {
    /// Disallow tracks, vias, and copper pours (default for synthetic keepouts).
    pub const ALL: Self = Self {
        tracks: true,
        vias: true,
        copper_pours: true,
    };

    /// Returns `true` when at least one modeled feature type is restricted.
    #[inline]
    pub const fn any(self) -> bool {
        self.tracks || self.vias || self.copper_pours
    }
}

impl Default for KeepoutRestrictions {
    fn default() -> Self {
        Self::ALL
    }
}

/// A routing keepout / obstacle region.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Keepout {
    /// Human-readable keepout label.
    pub name: String,
    /// Bounding rectangle (exact region when `polygon` is `None`).
    pub rect: Rect,
    /// Optional exact polygon boundary for non-rectangular keepout zones.
    pub polygon: Option<Polygon>,
    /// Copper layers on which this **Keepout** applies.
    pub layers: LayerSet,
    /// Independent per-feature restriction flags (tracks/teardrops, vias, copper pours).
    pub restrictions: KeepoutRestrictions,
}

/// How same-net pads connect to a poured **Filled Copper Zone**.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Hash)]
pub enum PadConnection {
    /// Connect same-net pads via **Thermal Relief** spokes (KiCad default).
    #[default]
    Thermal,
    /// Solid copper flood directly over same-net pads (no thermal cutout).
    Solid,
    /// **Thermal Relief** for **Through-Hole Pads (THT)**, solid for **Surface-Mount Pads (SMD)**.
    ThruHoleOnly,
    /// Do not connect same-net pads; clear them as foreign obstacles.
    None,
}

/// Policy controlling removal of isolated **Dead Copper** islands in a **Zone Outline**.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Hash)]
pub enum IslandRemoval {
    /// Remove all unconnected **Dead Copper** islands (KiCad default, mode `0`).
    #[default]
    Always,
    /// Keep all isolated copper islands (KiCad mode `1`).
    Never,
    /// Remove isolated islands whose area is strictly smaller than the given threshold in `nm²`
    /// (KiCad mode `2`).
    MinArea(u128),
}

/// A **Zone Outline** definition on a board (unfilled boundary and self-contained pour rules).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ZoneOutline {
    /// Electrical net assigned to this **Zone Outline**.
    pub net: NetId,
    /// Copper layer on which this **Zone Outline** is defined.
    pub layer: LayerId,
    /// Closed outer boundary polygon of the zone.
    pub outline: Polygon,
    /// Minimum **Edge-to-Edge Clearance** required around this zone (KiCad default: `0.5 mm`).
    pub clearance: Nm,
    /// Fill priority (default `0`; higher integer wins and knocks out lower-priority zones).
    pub priority: u32,
    /// Default connection mode for same-net pads without a per-pad `zone_connect` override.
    pub pad_connection: PadConnection,
    /// Minimum copper web thickness and lower bound on **Thermal Relief** spoke width
    /// (KiCad default: `0.25 mm`).
    pub min_thickness: Nm,
    /// Air gap around **Thermal Relief** pads (KiCad default: `0.5 mm`).
    pub thermal_gap: Nm,
    /// Spoke width for **Thermal Relief** pads (KiCad default: `0.5 mm`).
    pub thermal_bridge_width: Nm,
    /// Policy for removing or retaining isolated **Dead Copper** islands.
    pub island_removal: IslandRemoval,
}

impl ZoneOutline {
    /// KiCad default zone clearance (`0.5 mm`).
    pub const DEFAULT_CLEARANCE: Nm = Nm::from_um(500);
    /// KiCad default minimum copper web thickness (`0.25 mm`).
    pub const DEFAULT_MIN_THICKNESS: Nm = Nm::from_um(250);
    /// KiCad default **Thermal Relief** air gap (`0.5 mm`).
    pub const DEFAULT_THERMAL_GAP: Nm = Nm::from_um(500);
    /// KiCad default **Thermal Relief** spoke width (`0.5 mm`).
    pub const DEFAULT_THERMAL_BRIDGE_WIDTH: Nm = Nm::from_um(500);

    /// Construct a **Zone Outline** with KiCad-defaulted pour rules (`priority = 0`,
    /// [`PadConnection::Thermal`], `min_thickness = 0.25 mm`, `thermal_gap = 0.5 mm`,
    /// `thermal_bridge_width = 0.5 mm`, [`IslandRemoval::Always`]).
    pub fn new(net: NetId, layer: LayerId, outline: Polygon, clearance: Nm) -> Self {
        Self {
            net,
            layer,
            outline,
            clearance,
            priority: 0,
            pad_connection: PadConnection::default(),
            min_thickness: Self::DEFAULT_MIN_THICKNESS,
            thermal_gap: Self::DEFAULT_THERMAL_GAP,
            thermal_bridge_width: Self::DEFAULT_THERMAL_BRIDGE_WIDTH,
            island_removal: IslandRemoval::default(),
        }
    }
}

/// Global PCB manufacturing / routing design rules.
///
/// Separates preferred **Routing Targets** (`trace_width`, `clearance`,
/// `via_diameter`, `via_drill`) from hard **DRC Floors** (`min_*`). When any
/// `min_*` floor is `None`, it falls back to the corresponding routing target
/// (or `(via_diameter - via_drill) / 2` for annular ring).
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct DesignRules {
    /// Preferred **Routing Target** trace width.
    pub trace_width: Nm,
    /// Default **Edge-to-Edge Clearance** (typically the `"Default"` netclass clearance).
    pub clearance: Nm,
    /// Preferred **Routing Target** via outer diameter.
    pub via_diameter: Nm,
    /// Preferred **Routing Target** via drill diameter.
    pub via_drill: Nm,
    /// Hard minimum **Signed Board Margin** from copper to the board edge or cutouts.
    pub edge_clearance: Nm,
    /// Hard **DRC Floor** minimum trace width (`None` falls back to `trace_width`).
    pub min_trace_width: Option<Nm>,
    /// Hard **DRC Floor** minimum copper-to-copper **Edge-to-Edge Clearance**
    /// (`None` falls back to `clearance`).
    pub min_clearance: Option<Nm>,
    /// Hard **DRC Floor** minimum via outer diameter (`None` falls back to `via_diameter`).
    pub min_via_diameter: Option<Nm>,
    /// Hard **DRC Floor** minimum via drill diameter (`None` falls back to `via_drill`).
    pub min_via_drill: Option<Nm>,
    /// Hard **DRC Floor** minimum via annular ring (`None` falls back to
    /// `(via_diameter - via_drill) / 2`).
    pub min_via_annular_ring: Option<Nm>,
    /// When `false` (default), vias may not overlap same-net SMD pad copper
    /// (enforces dog-bone fanout instead of via-in-pad).
    pub allow_via_in_pad: bool,
    /// When `false` (default), every via must be a **Through-Via** spanning from
    /// the outermost top copper layer to the outermost bottom copper layer;
    /// **Blind/Buried Vias** are disallowed.
    pub allow_blind_buried_vias: bool,
}

impl DesignRules {
    /// Effective **DRC Floor** minimum trace width (`min_trace_width.unwrap_or(trace_width)`).
    #[inline]
    pub const fn effective_min_trace_width(&self) -> Nm {
        match self.min_trace_width {
            Some(v) => v,
            None => self.trace_width,
        }
    }

    /// Effective **DRC Floor** minimum copper-to-copper **Edge-to-Edge Clearance**
    /// (`min_clearance.unwrap_or(clearance)`).
    #[inline]
    pub const fn effective_min_clearance(&self) -> Nm {
        match self.min_clearance {
            Some(v) => v,
            None => self.clearance,
        }
    }

    /// Effective **DRC Floor** minimum via outer diameter (`min_via_diameter.unwrap_or(via_diameter)`).
    #[inline]
    pub const fn effective_min_via_diameter(&self) -> Nm {
        match self.min_via_diameter {
            Some(v) => v,
            None => self.via_diameter,
        }
    }

    /// Effective **DRC Floor** minimum via drill diameter (`min_via_drill.unwrap_or(via_drill)`).
    #[inline]
    pub const fn effective_min_via_drill(&self) -> Nm {
        match self.min_via_drill {
            Some(v) => v,
            None => self.via_drill,
        }
    }

    /// Effective **DRC Floor** minimum via annular ring (`min_via_annular_ring` or
    /// `(via_diameter - via_drill) / 2`).
    #[inline]
    pub const fn effective_min_via_annular_ring(&self) -> Nm {
        match self.min_via_annular_ring {
            Some(v) => v,
            None => {
                let diff = self.via_diameter.0 - self.via_drill.0;
                if diff <= 0 { Nm::ZERO } else { Nm(diff / 2) }
            }
        }
    }
}

impl Default for DesignRules {
    fn default() -> Self {
        Self {
            trace_width: Nm::from_um(250),    // 0.25 mm
            clearance: Nm::from_um(200),      // 0.20 mm
            via_diameter: Nm::from_um(600),   // 0.60 mm
            via_drill: Nm::from_um(300),      // 0.30 mm
            edge_clearance: Nm::from_um(500), // 0.50 mm
            min_trace_width: None,
            min_clearance: None,
            min_via_diameter: None,
            min_via_drill: None,
            min_via_annular_ring: None,
            allow_via_in_pad: false,
            allow_blind_buried_vias: false,
        }
    }
}
