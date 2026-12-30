use std::cmp::Ordering;
use std::collections::HashSet;
use std::fmt;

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

/// Validation failure for a `Board` definition.
#[non_exhaustive]
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum BoardValidationError {
    /// Board has zero copper layers.
    EmptyLayers,
    /// Board exceeds the maximum supported copper layer count (`u8::MAX`).
    TooManyLayers {
        /// Number of copper layers provided.
        count: usize,
    },
    /// Two layers in `Board::layers` share the same [`LayerId`].
    DuplicateLayerId {
        /// Duplicated layer identifier.
        layer: LayerId,
    },
    /// `Board::layers` is not in strictly increasing stackup order.
    UnsortedLayerIds {
        /// Preceding layer identifier.
        prev: LayerId,
        /// Out-of-order layer identifier.
        current: LayerId,
    },

    /// **Board Outline** rectangle has non-positive width or height.
    InvalidOutline {
        /// Outline width.
        width: Nm,
        /// Outline height.
        height: Nm,
    },
    /// `Board::outline` bounding box does not enclose `Board::outline_polygon`.
    OutlineDoesNotEnclosePolygon,
    /// Polygon has fewer than 3 vertices or zero exact shoelace area.
    DegeneratePolygon {
        /// Human-readable subject naming the offending polygon.
        subject: String,
        /// Number of vertices present on the polygon.
        vertex_count: usize,
    },

    /// Global design rule field has an out-of-range or inconsistent value.
    InvalidDesignRule {
        /// Name of the invalid `DesignRules` field.
        field: &'static str,
        /// Invalid value observed.
        value: Nm,
    },
    /// Via drill diameter is greater than or equal to via outer diameter.
    ViaDrillNotSmallerThanDiameter {
        /// Via drill diameter.
        via_drill: Nm,
        /// Via outer diameter.
        via_diameter: Nm,
    },

    /// Two nets in `Board::nets` share the same [`NetId`].
    DuplicateNetId {
        /// Duplicated net identifier.
        net: NetId,
    },
    /// Per-net rule override has an out-of-range or inconsistent value.
    InvalidNetRule {
        /// Identifier of the offending net.
        net: NetId,
        /// Name of the offending net.
        net_name: String,
        /// Name of the invalid `Net` field.
        field: &'static str,
        /// Invalid value observed.
        value: Nm,
    },

    /// Two pads in `Board::pads` share the same [`PadId`].
    DuplicatePadId {
        /// Duplicated pad identifier.
        pad: PadId,
    },
    /// Pad references a [`NetId`] not present in `Board::nets`.
    UnknownPadNet {
        /// Name of the offending pad.
        pad: String,
        /// Unknown net identifier.
        net: NetId,
    },
    /// Pad has an empty `LayerSet::Some(vec![])`.
    EmptyPadLayers {
        /// Name of the offending pad.
        pad: String,
    },
    /// Pad references a [`LayerId`] not present in `Board::layers`.
    UnknownPadLayer {
        /// Name of the offending pad.
        pad: String,
        /// Unknown layer identifier.
        layer: LayerId,
    },
    /// Pad center lies outside the axis-aligned **Board Outline** rectangle.
    PadOutsideOutline {
        /// Name of the offending pad.
        pad: String,
        /// Out-of-bounds pad center coordinate.
        position: Point,
    },
    /// Pad copper shape has non-positive dimensions or invalid corner radius.
    InvalidPadShape {
        /// Name of the offending pad.
        pad: String,
        /// Explanation of the shape failure.
        reason: &'static str,
    },
    /// Pad drill diameter is non-positive.
    InvalidPadDrill {
        /// Name of the offending pad.
        pad: String,
        /// Invalid drill diameter.
        drill: Nm,
    },
    /// Pad rotation in millidegrees lies outside `[0, 360_000)`.
    InvalidPadRotation {
        /// Name of the offending pad.
        pad: String,
        /// Out-of-range rotation in millidegrees.
        rotation_mdeg: i32,
    },

    /// **Keepout** has an empty `LayerSet::Some(vec![])`.
    EmptyKeepoutLayers {
        /// Name of the offending keepout.
        keepout: String,
    },
    /// **Keepout** has all restriction flags set to `false`.
    EmptyKeepoutRestrictions {
        /// Name of the offending keepout.
        keepout: String,
    },
    /// **Keepout** references a [`LayerId`] not present in `Board::layers`.
    UnknownKeepoutLayer {
        /// Name of the offending keepout.
        keepout: String,
        /// Unknown layer identifier.
        layer: LayerId,
    },
    /// **Keepout** bounding rectangle has non-positive width or height.
    InvalidKeepoutRect {
        /// Name of the offending keepout.
        keepout: String,
        /// Keepout rectangle width.
        width: Nm,
        /// Keepout rectangle height.
        height: Nm,
    },
    /// **Keepout** bounding rectangle does not enclose its polygon boundary.
    KeepoutRectDoesNotEnclosePolygon {
        /// Name of the offending keepout.
        keepout: String,
    },

    /// **Zone Outline** references a [`NetId`] not present in `Board::nets`.
    UnknownZoneNet {
        /// Zero-based index of the zone in `Board::zones`.
        index: usize,
        /// Unknown net identifier.
        net: NetId,
    },
    /// **Zone Outline** references a [`LayerId`] not present in `Board::layers`.
    UnknownZoneLayer {
        /// Zero-based index of the zone in `Board::zones`.
        index: usize,
        /// Unknown layer identifier.
        layer: LayerId,
    },
    /// **Zone Outline** clearance is negative.
    InvalidZoneClearance {
        /// Zero-based index of the zone in `Board::zones`.
        index: usize,
        /// Invalid negative clearance.
        clearance: Nm,
    },
    /// **Zone Outline** pour rule parameter has an out-of-range value.
    InvalidZoneRule {
        /// Zero-based index of the zone in `Board::zones`.
        index: usize,
        /// Name of the invalid `ZoneOutline` field.
        field: &'static str,
        /// Invalid value observed.
        value: Nm,
    },
}

impl fmt::Display for BoardValidationError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::EmptyLayers => write!(f, "board must have at least one copper layer"),
            Self::TooManyLayers { count } => write!(
                f,
                "board has {count} copper layers, exceeding maximum of {}",
                u8::MAX
            ),
            Self::DuplicateLayerId { layer } => write!(f, "duplicate copper layer id {layer}"),
            Self::UnsortedLayerIds { prev, current } => write!(
                f,
                "copper layers must be in strictly increasing stackup order (found {current} after {prev})"
            ),
            Self::InvalidOutline { width, height } => write!(
                f,
                "board outline must have positive width and height (got {width} x {height})"
            ),
            Self::OutlineDoesNotEnclosePolygon => {
                write!(
                    f,
                    "board outline bounding box does not enclose outline_polygon"
                )
            }
            Self::DegeneratePolygon {
                subject,
                vertex_count,
            } => write!(
                f,
                "polygon '{subject}' is degenerate (vertices: {vertex_count}, requires >= 3 vertices and non-zero area)"
            ),
            Self::InvalidDesignRule { field, value } => {
                write!(f, "design rule '{field}' has invalid value {value}")
            }
            Self::ViaDrillNotSmallerThanDiameter {
                via_drill,
                via_diameter,
            } => write!(
                f,
                "via drill ({via_drill}) must be strictly smaller than via diameter ({via_diameter})"
            ),
            Self::DuplicateNetId { net } => write!(f, "duplicate net id {net}"),
            Self::InvalidNetRule {
                net,
                net_name,
                field,
                value,
            } => write!(
                f,
                "net {net} ('{net_name}') rule override '{field}' has invalid value {value}"
            ),
            Self::DuplicatePadId { pad } => write!(f, "duplicate pad id {pad}"),
            Self::UnknownPadNet { pad, net } => {
                write!(f, "pad '{pad}' references unknown net {net}")
            }
            Self::EmptyPadLayers { pad } => write!(f, "pad '{pad}' has an empty layer set"),
            Self::UnknownPadLayer { pad, layer } => {
                write!(f, "pad '{pad}' references unknown layer {layer}")
            }
            Self::PadOutsideOutline { pad, position } => write!(
                f,
                "pad '{pad}' at ({}, {}) lies outside board outline",
                position.x, position.y
            ),
            Self::InvalidPadShape { pad, reason } => {
                write!(f, "pad '{pad}' has invalid shape: {reason}")
            }
            Self::InvalidPadDrill { pad, drill } => {
                write!(f, "pad '{pad}' drill must be positive (got {drill})")
            }
            Self::InvalidPadRotation { pad, rotation_mdeg } => write!(
                f,
                "pad '{pad}' rotation {rotation_mdeg} mdeg is outside [0, 360000)"
            ),
            Self::EmptyKeepoutLayers { keepout } => {
                write!(f, "keepout '{keepout}' has an empty layer set")
            }
            Self::EmptyKeepoutRestrictions { keepout } => {
                write!(f, "keepout '{keepout}' has no active restrictions")
            }
            Self::UnknownKeepoutLayer { keepout, layer } => {
                write!(f, "keepout '{keepout}' references unknown layer {layer}")
            }
            Self::InvalidKeepoutRect {
                keepout,
                width,
                height,
            } => write!(
                f,
                "keepout '{keepout}' rect must have positive width and height (got {width} x {height})"
            ),
            Self::KeepoutRectDoesNotEnclosePolygon { keepout } => {
                write!(f, "keepout '{keepout}' rect does not enclose its polygon")
            }
            Self::UnknownZoneNet { index, net } => {
                write!(f, "zone outline #{index} references unknown net {net}")
            }
            Self::UnknownZoneLayer { index, layer } => {
                write!(f, "zone outline #{index} references unknown layer {layer}")
            }
            Self::InvalidZoneClearance { index, clearance } => write!(
                f,
                "zone outline #{index} clearance must be non-negative (got {clearance})"
            ),
            Self::InvalidZoneRule {
                index,
                field,
                value,
            } => write!(
                f,
                "zone outline #{index} rule '{field}' has invalid value {value}"
            ),
        }
    }
}

impl std::error::Error for BoardValidationError {}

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

    /// Validate structural invariants on the board before routing.
    ///
    /// Runs fail-fast in `O(L + N + P + K + Z)` linear time over layers, nets,
    /// pads, keepouts, and zone outlines, enforcing:
    ///
    /// - **Layers**: non-empty, at most `u8::MAX` layers, with unique `LayerId`s
    ///   in strictly increasing stackup order.
    /// - **Outline & polygons**: positive `outline` dimensions; `outline_polygon`,
    ///   `cutouts`, `keepout.polygon`, and `zone.outline` each have `>= 3` vertices
    ///   and non-zero exact `i128` shoelace area; `outline` encloses
    ///   `outline_polygon.bbox()`, and each `keepout.rect` has positive dimensions
    ///   and encloses its `keepout.polygon.bbox()`.
    /// - **Design rules & per-net overrides**: positive **Routing Targets**
    ///   (`trace_width`, `via_diameter`, `via_drill` with `via_drill < via_diameter`),
    ///   non-negative `clearance` and `edge_clearance`, **DRC Floors** satisfying
    ///   `min_* <= target` (permitting `0` for `min_trace_width`, `min_clearance`,
    ///   and `min_via_annular_ring`), `effective_min_via_drill() < effective_min_via_diameter()`,
    ///   and `(via_diameter - via_drill) / 2 >= effective_min_via_annular_ring()`;
    ///   unique `NetId`s with positive optional `trace_width`, effective **DRC Floor**
    ///   `effective_min_trace_width(net.id) <= net_target` (requiring non-negative explicit
    ///   `min_trace_width <= net_target`, and `trace_width >= rules.min_trace_width` when
    ///   `net.min_trace_width` is `None`), and non-negative optional `clearance`.
    /// - **Pads**: unique `PadId`s, valid `net` and non-empty `layers` references,
    ///   positive shape dimensions (with `0 <= corner_radius <= min(w, h) / 2` for
    ///   `RoundRect`), positive optional `drill` (allowing NPTH `drill == diameter`),
    ///   and `0 <= rotation_mdeg < 360_000`.
    /// - **Keepouts & zone outlines**: non-empty valid layer references on keepouts,
    ///   valid net and layer references and non-negative clearance on zone outlines.
    ///
    /// # Pad containment (ADR-0001)
    ///
    /// Pad positions are validated against the axis-aligned **Board Outline**
    /// bounding box (`self.outline.contains_point(pad.position)`), not strict
    /// **Board Substrate** containment (`self.contains_point(pad.position)`).
    /// This preserves the routing grid coordinate frame without rejecting real-world
    /// KiCad boards containing castellated edge pads, overhanging shield tabs, or
    /// NPTH mounting holes centered inside `Edge.Cuts` cutouts. Callers requiring
    /// strict substrate containment should check [`Board::contains_point`] directly.
    pub fn validate(&self) -> Result<(), BoardValidationError> {
        // 1. Layers: non-empty, <= u8::MAX, unique, strictly increasing stackup order.
        if self.layers.is_empty() {
            return Err(BoardValidationError::EmptyLayers);
        }
        // `LayerId` is a `u8` (0..=255), and `u8::MAX` (255) is the canonical copper layer
        // count cap so downstream routers can reserve `255` as a sentinel slot if needed.
        if self.layers.len() > u8::MAX as usize {
            return Err(BoardValidationError::TooManyLayers {
                count: self.layers.len(),
            });
        }
        let mut layer_ids = HashSet::with_capacity(self.layers.len());
        let mut prev_layer: Option<LayerId> = None;
        for layer in &self.layers {
            if let Some(prev) = prev_layer {
                match layer.id.cmp(&prev) {
                    Ordering::Greater => {}
                    Ordering::Equal => {
                        return Err(BoardValidationError::DuplicateLayerId { layer: layer.id });
                    }
                    Ordering::Less => {
                        return Err(if layer_ids.contains(&layer.id) {
                            BoardValidationError::DuplicateLayerId { layer: layer.id }
                        } else {
                            BoardValidationError::UnsortedLayerIds {
                                prev,
                                current: layer.id,
                            }
                        });
                    }
                }
            }
            layer_ids.insert(layer.id);
            prev_layer = Some(layer.id);
        }

        // 2. Board outline, outline_polygon, and cutouts.
        let outline_w = self.outline.width();
        let outline_h = self.outline.height();
        if outline_w <= Nm::ZERO || outline_h <= Nm::ZERO {
            return Err(BoardValidationError::InvalidOutline {
                width: outline_w,
                height: outline_h,
            });
        }
        if let Some(poly) = &self.outline_polygon {
            validate_polygon(poly, || "outline_polygon".to_string())?;
            if let Some(bbox) = poly.bbox()
                && !self.outline.contains_rect(bbox)
            {
                return Err(BoardValidationError::OutlineDoesNotEnclosePolygon);
            }
        }
        for (i, cutout) in self.cutouts.iter().enumerate() {
            validate_polygon(cutout, || format!("cutout[{i}]"))?;
        }

        // 3. Global design rules (Routing Targets + DRC Floors).
        if self.rules.trace_width <= Nm::ZERO {
            return Err(BoardValidationError::InvalidDesignRule {
                field: "trace_width",
                value: self.rules.trace_width,
            });
        }
        if self.rules.clearance < Nm::ZERO {
            return Err(BoardValidationError::InvalidDesignRule {
                field: "clearance",
                value: self.rules.clearance,
            });
        }
        if self.rules.via_diameter <= Nm::ZERO {
            return Err(BoardValidationError::InvalidDesignRule {
                field: "via_diameter",
                value: self.rules.via_diameter,
            });
        }
        if self.rules.via_drill <= Nm::ZERO {
            return Err(BoardValidationError::InvalidDesignRule {
                field: "via_drill",
                value: self.rules.via_drill,
            });
        }
        if self.rules.via_drill >= self.rules.via_diameter {
            return Err(BoardValidationError::ViaDrillNotSmallerThanDiameter {
                via_drill: self.rules.via_drill,
                via_diameter: self.rules.via_diameter,
            });
        }
        if self.rules.edge_clearance < Nm::ZERO {
            return Err(BoardValidationError::InvalidDesignRule {
                field: "edge_clearance",
                value: self.rules.edge_clearance,
            });
        }
        // DRC Floors: min_* must be within bounds and <= their corresponding Routing Target.
        if let Some(min_tw) = self.rules.min_trace_width
            && (min_tw < Nm::ZERO || min_tw > self.rules.trace_width)
        {
            return Err(BoardValidationError::InvalidDesignRule {
                field: "min_trace_width",
                value: min_tw,
            });
        }
        if let Some(min_clr) = self.rules.min_clearance
            && (min_clr < Nm::ZERO || min_clr > self.rules.clearance)
        {
            return Err(BoardValidationError::InvalidDesignRule {
                field: "min_clearance",
                value: min_clr,
            });
        }
        if let Some(min_vd) = self.rules.min_via_diameter
            && (min_vd <= Nm::ZERO || min_vd > self.rules.via_diameter)
        {
            return Err(BoardValidationError::InvalidDesignRule {
                field: "min_via_diameter",
                value: min_vd,
            });
        }
        if let Some(min_vdr) = self.rules.min_via_drill
            && (min_vdr <= Nm::ZERO || min_vdr > self.rules.via_drill)
        {
            return Err(BoardValidationError::InvalidDesignRule {
                field: "min_via_drill",
                value: min_vdr,
            });
        }
        let eff_min_vd = self.rules.effective_min_via_diameter();
        let eff_min_vdr = self.rules.effective_min_via_drill();
        if eff_min_vdr >= eff_min_vd {
            return Err(BoardValidationError::ViaDrillNotSmallerThanDiameter {
                via_drill: eff_min_vdr,
                via_diameter: eff_min_vd,
            });
        }
        if let Some(min_ar) = self.rules.min_via_annular_ring
            && min_ar < Nm::ZERO
        {
            return Err(BoardValidationError::InvalidDesignRule {
                field: "min_via_annular_ring",
                value: min_ar,
            });
        }
        let target_annular = Nm((self.rules.via_diameter.0 - self.rules.via_drill.0) / 2);
        let eff_min_ar = self.rules.effective_min_via_annular_ring();
        if target_annular < eff_min_ar {
            return Err(BoardValidationError::InvalidDesignRule {
                field: "min_via_annular_ring",
                value: eff_min_ar,
            });
        }

        // 4. Nets: unique NetId and valid per-net rule overrides.
        let mut net_ids = HashSet::with_capacity(self.nets.len());
        for net in &self.nets {
            if !net_ids.insert(net.id) {
                return Err(BoardValidationError::DuplicateNetId { net: net.id });
            }
            if let Some(w) = net.trace_width
                && w <= Nm::ZERO
            {
                return Err(BoardValidationError::InvalidNetRule {
                    net: net.id,
                    net_name: net.name.clone(),
                    field: "trace_width",
                    value: w,
                });
            }
            let net_target_width = net.trace_width.unwrap_or(self.rules.trace_width);
            if let Some(min_w) = net.min_trace_width {
                if min_w < Nm::ZERO || min_w > net_target_width {
                    return Err(BoardValidationError::InvalidNetRule {
                        net: net.id,
                        net_name: net.name.clone(),
                        field: "min_trace_width",
                        value: min_w,
                    });
                }
            } else if let Some(w) = net.trace_width
                && let Some(board_floor) = self.rules.min_trace_width
                && w < board_floor
            {
                return Err(BoardValidationError::InvalidNetRule {
                    net: net.id,
                    net_name: net.name.clone(),
                    field: "trace_width",
                    value: w,
                });
            }
            if let Some(c) = net.clearance
                && c < Nm::ZERO
            {
                return Err(BoardValidationError::InvalidNetRule {
                    net: net.id,
                    net_name: net.name.clone(),
                    field: "clearance",
                    value: c,
                });
            }
        }

        // 5. Pads: unique PadId, referential integrity, outline containment, shape/drill/rotation.
        let mut pad_ids = HashSet::with_capacity(self.pads.len());
        for pad in &self.pads {
            if !pad_ids.insert(pad.id) {
                return Err(BoardValidationError::DuplicatePadId { pad: pad.id });
            }
            if let Some(net_id) = pad.net
                && !net_ids.contains(&net_id)
            {
                return Err(BoardValidationError::UnknownPadNet {
                    pad: pad.name.clone(),
                    net: net_id,
                });
            }
            if let Err(err) = validate_layer_set(&pad.layers, &layer_ids) {
                return Err(match err {
                    LayerSetError::Empty => BoardValidationError::EmptyPadLayers {
                        pad: pad.name.clone(),
                    },
                    LayerSetError::Unknown(layer) => BoardValidationError::UnknownPadLayer {
                        pad: pad.name.clone(),
                        layer,
                    },
                });
            }
            if !self.outline.contains_point(pad.position) {
                return Err(BoardValidationError::PadOutsideOutline {
                    pad: pad.name.clone(),
                    position: pad.position,
                });
            }
            validate_pad_shape(pad)?;
            if let Some(drill) = pad.drill
                && drill <= Nm::ZERO
            {
                return Err(BoardValidationError::InvalidPadDrill {
                    pad: pad.name.clone(),
                    drill,
                });
            }
            if !(0..360_000).contains(&pad.rotation_mdeg) {
                return Err(BoardValidationError::InvalidPadRotation {
                    pad: pad.name.clone(),
                    rotation_mdeg: pad.rotation_mdeg,
                });
            }
        }

        // 6. Keepouts: layer references, active restrictions, positive rect, polygon validity & rect enclosure.
        for keepout in &self.keepouts {
            if let Err(err) = validate_layer_set(&keepout.layers, &layer_ids) {
                return Err(match err {
                    LayerSetError::Empty => BoardValidationError::EmptyKeepoutLayers {
                        keepout: keepout.name.clone(),
                    },
                    LayerSetError::Unknown(layer) => BoardValidationError::UnknownKeepoutLayer {
                        keepout: keepout.name.clone(),
                        layer,
                    },
                });
            }
            if !keepout.restrictions.any() {
                return Err(BoardValidationError::EmptyKeepoutRestrictions {
                    keepout: keepout.name.clone(),
                });
            }
            let kw = keepout.rect.width();
            let kh = keepout.rect.height();
            if kw <= Nm::ZERO || kh <= Nm::ZERO {
                return Err(BoardValidationError::InvalidKeepoutRect {
                    keepout: keepout.name.clone(),
                    width: kw,
                    height: kh,
                });
            }
            if let Some(poly) = &keepout.polygon {
                validate_polygon(poly, || format!("keepout '{}'", keepout.name))?;
                if let Some(bbox) = poly.bbox()
                    && !keepout.rect.contains_rect(bbox)
                {
                    return Err(BoardValidationError::KeepoutRectDoesNotEnclosePolygon {
                        keepout: keepout.name.clone(),
                    });
                }
            }
        }

        // 7. Zone outlines: net & layer references, non-negative clearance, non-degenerate polygon.
        for (index, zone) in self.zones.iter().enumerate() {
            if !net_ids.contains(&zone.net) {
                return Err(BoardValidationError::UnknownZoneNet {
                    index,
                    net: zone.net,
                });
            }
            if !layer_ids.contains(&zone.layer) {
                return Err(BoardValidationError::UnknownZoneLayer {
                    index,
                    layer: zone.layer,
                });
            }
            if zone.clearance < Nm::ZERO {
                return Err(BoardValidationError::InvalidZoneClearance {
                    index,
                    clearance: zone.clearance,
                });
            }
            if zone.min_thickness <= Nm::ZERO {
                return Err(BoardValidationError::InvalidZoneRule {
                    index,
                    field: "min_thickness",
                    value: zone.min_thickness,
                });
            }
            if zone.thermal_gap < Nm::ZERO {
                return Err(BoardValidationError::InvalidZoneRule {
                    index,
                    field: "thermal_gap",
                    value: zone.thermal_gap,
                });
            }
            if zone.thermal_bridge_width <= Nm::ZERO {
                return Err(BoardValidationError::InvalidZoneRule {
                    index,
                    field: "thermal_bridge_width",
                    value: zone.thermal_bridge_width,
                });
            }
            validate_polygon(&zone.outline, || format!("zone[{index}]"))?;
        }

        Ok(())
    }
}

enum LayerSetError {
    Empty,
    Unknown(LayerId),
}

fn validate_layer_set(
    layers: &LayerSet,
    valid_layers: &HashSet<LayerId>,
) -> Result<(), LayerSetError> {
    match layers {
        LayerSet::All => Ok(()),
        LayerSet::Single(layer) => {
            if valid_layers.contains(layer) {
                Ok(())
            } else {
                Err(LayerSetError::Unknown(*layer))
            }
        }
        LayerSet::Some(list) => {
            if list.is_empty() {
                return Err(LayerSetError::Empty);
            }
            for &layer in list {
                if !valid_layers.contains(&layer) {
                    return Err(LayerSetError::Unknown(layer));
                }
            }
            Ok(())
        }
    }
}

fn validate_polygon(
    poly: &Polygon,
    subject: impl FnOnce() -> String,
) -> Result<(), BoardValidationError> {
    if poly.is_degenerate() {
        return Err(BoardValidationError::DegeneratePolygon {
            subject: subject(),
            vertex_count: poly.vertices.len(),
        });
    }
    Ok(())
}

fn validate_pad_shape(pad: &Pad) -> Result<(), BoardValidationError> {
    let err = |reason: &'static str| BoardValidationError::InvalidPadShape {
        pad: pad.name.clone(),
        reason,
    };
    match pad.shape {
        PadShape::Circle { diameter } => {
            if diameter <= Nm::ZERO {
                return Err(err("circle diameter must be positive"));
            }
        }
        PadShape::Rect { width, height } => {
            if width <= Nm::ZERO || height <= Nm::ZERO {
                return Err(err("rect width and height must be positive"));
            }
        }
        PadShape::Oval { width, height } => {
            if width <= Nm::ZERO || height <= Nm::ZERO {
                return Err(err("oval width and height must be positive"));
            }
        }
        PadShape::RoundRect {
            width,
            height,
            corner_radius,
        } => {
            if width <= Nm::ZERO || height <= Nm::ZERO {
                return Err(err("roundrect width and height must be positive"));
            }
            if corner_radius < Nm::ZERO {
                return Err(err("roundrect corner_radius must be non-negative"));
            }
            if corner_radius.0 > width.min(height).0 / 2 {
                return Err(err(
                    "roundrect corner_radius exceeds half of min(width, height)",
                ));
            }
        }
    }
    Ok(())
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
            zone_connect: None,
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

    /// Add a copper zone outline definition with KiCad-defaulted pour rules.
    pub fn add_zone(&mut self, net: NetId, layer: LayerId, outline: Polygon, clearance: Nm) {
        self.zones
            .push(ZoneOutline::new(net, layer, outline, clearance));
    }

    /// Add a fully configured copper **Zone Outline** definition.
    pub fn add_zone_outline(&mut self, zone: ZoneOutline) {
        self.zones.push(zone);
    }

    /// Consume this builder and produce the finished [`Board`].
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

    fn minimal_valid_board() -> Board {
        let mut b = Board::builder("valid", Rect::from_mm(0.0, 0.0, 20.0, 10.0));
        let n1 = b.add_net("SIG1");
        b.add_smd_circle_pad(
            "U1.1",
            Point::mm(4.0, 5.0),
            Nm::from_mm(1.0),
            LayerId::TOP,
            Some(n1),
        );
        b.build()
    }

    fn triangle(a: Point, b: Point, c: Point) -> Polygon {
        Polygon::new(vec![a, b, c])
    }

    #[test]
    fn validation_catches_out_of_bounds_pad() {
        let mut b = Board::builder("bad", Rect::from_mm(0.0, 0.0, 10.0, 10.0));
        let n1 = b.add_net("SIG1");
        let pos = Point::mm(15.0, 5.0);
        b.add_smd_circle_pad("P1", pos, Nm::from_mm(1.0), LayerId::TOP, Some(n1));
        assert_eq!(
            b.build().validate(),
            Err(BoardValidationError::PadOutsideOutline {
                pad: "P1".into(),
                position: pos,
            })
        );
    }

    #[test]
    fn validation_layer_invariants() {
        // Empty layers.
        let mut board = minimal_valid_board();
        board.layers.clear();
        assert_eq!(board.validate(), Err(BoardValidationError::EmptyLayers));

        // Exactly u8::MAX (255) unique sorted layers is valid.
        let mut board = minimal_valid_board();
        board.layers = (0..u8::MAX)
            .map(|i| Layer::new(LayerId(i), format!("L{i}")))
            .collect();
        assert_eq!(board.validate(), Ok(()));

        // More than u8::MAX (256) layers is rejected.
        let mut board = minimal_valid_board();
        board.layers = (0..=u8::MAX)
            .map(|i| Layer::new(LayerId(i), format!("L{i}")))
            .collect();
        assert_eq!(
            board.validate(),
            Err(BoardValidationError::TooManyLayers { count: 256 })
        );

        // Adjacent duplicate LayerId.
        let mut board = minimal_valid_board();
        board.layers = vec![
            Layer::new(LayerId(0), "F.Cu"),
            Layer::new(LayerId(0), "Dup.Cu"),
        ];
        assert_eq!(
            board.validate(),
            Err(BoardValidationError::DuplicateLayerId { layer: LayerId(0) })
        );

        // Non-adjacent duplicate LayerId (0, 2, 0).
        let mut board = minimal_valid_board();
        board.layers = vec![
            Layer::new(LayerId(0), "F.Cu"),
            Layer::new(LayerId(2), "In1.Cu"),
            Layer::new(LayerId(0), "Dup.Cu"),
        ];
        assert_eq!(
            board.validate(),
            Err(BoardValidationError::DuplicateLayerId { layer: LayerId(0) })
        );

        // Unsorted LayerIds (1, 0).
        let mut board = minimal_valid_board();
        board.layers = vec![
            Layer::new(LayerId(1), "B.Cu"),
            Layer::new(LayerId(0), "F.Cu"),
        ];
        assert_eq!(
            board.validate(),
            Err(BoardValidationError::UnsortedLayerIds {
                prev: LayerId(1),
                current: LayerId(0),
            })
        );

        // Unsorted LayerIds in middle (0, 3, 1).
        let mut board = minimal_valid_board();
        board.layers = vec![
            Layer::new(LayerId(0), "F.Cu"),
            Layer::new(LayerId(3), "B.Cu"),
            Layer::new(LayerId(1), "In1.Cu"),
        ];
        assert_eq!(
            board.validate(),
            Err(BoardValidationError::UnsortedLayerIds {
                prev: LayerId(3),
                current: LayerId(1),
            })
        );
    }

    #[test]
    fn validation_outline_polygon_and_cutout_invariants() {
        // Zero and inverted outline width/height.
        for (min, max) in [
            (Point::nm(0, 0), Point::nm(0, 10)),
            (Point::nm(0, 0), Point::nm(10, 0)),
            (Point::nm(10, 0), Point::nm(5, 10)),
            (Point::nm(0, 10), Point::nm(10, 5)),
        ] {
            let mut board = minimal_valid_board();
            board.pads.clear();
            board.outline = Rect { min, max };
            assert_eq!(
                board.validate(),
                Err(BoardValidationError::InvalidOutline {
                    width: board.outline.width(),
                    height: board.outline.height(),
                })
            );
        }

        // Valid 3-vertex outline_polygon and 4-vertex cutout.
        let mut board = minimal_valid_board();
        board.outline_polygon = Some(triangle(
            Point::mm(0.0, 0.0),
            Point::mm(20.0, 0.0),
            Point::mm(0.0, 10.0),
        ));
        board
            .cutouts
            .push(Polygon::from_rect(Rect::from_mm(2.0, 2.0, 4.0, 4.0)));
        // Pad inside outline bbox (and outside triangle / inside cutout) is valid per ADR-0001.
        board.pads[0].position = Point::mm(19.0, 9.0);
        assert!(!board.contains_point(board.pads[0].position));
        assert_eq!(board.validate(), Ok(()));

        // outline_polygon with < 3 vertices.
        let mut board = minimal_valid_board();
        board.outline_polygon = Some(Polygon::new(vec![Point::mm(0.0, 0.0), Point::mm(5.0, 0.0)]));
        assert_eq!(
            board.validate(),
            Err(BoardValidationError::DegeneratePolygon {
                subject: "outline_polygon".into(),
                vertex_count: 2,
            })
        );

        // outline_polygon with >= 3 collinear vertices at large coordinates (exact i128).
        let base: i64 = 1_000_000_000_000_000;
        let mut board = minimal_valid_board();
        board.pads.clear();
        board.outline = Rect::new(Point::nm(base, base), Point::nm(base + 100, base + 100));
        board.outline_polygon = Some(Polygon::new(vec![
            Point::nm(base, base),
            Point::nm(base + 3, base + 6),
            Point::nm(base + 7, base + 14),
        ]));
        assert_eq!(
            board.validate(),
            Err(BoardValidationError::DegeneratePolygon {
                subject: "outline_polygon".into(),
                vertex_count: 3,
            })
        );

        // outline_polygon protruding outside board.outline.
        let mut board = minimal_valid_board();
        board.outline_polygon = Some(triangle(
            Point::mm(0.0, 0.0),
            Point::mm(21.0, 0.0),
            Point::mm(0.0, 10.0),
        ));
        assert_eq!(
            board.validate(),
            Err(BoardValidationError::OutlineDoesNotEnclosePolygon)
        );

        // Degenerate cutout (< 3 vertices and collinear).
        let mut board = minimal_valid_board();
        board.cutouts.push(Polygon::new(vec![Point::mm(1.0, 1.0)]));
        assert_eq!(
            board.validate(),
            Err(BoardValidationError::DegeneratePolygon {
                subject: "cutout[0]".into(),
                vertex_count: 1,
            })
        );

        let mut board = minimal_valid_board();
        board.cutouts.push(Polygon::new(vec![
            Point::mm(1.0, 1.0),
            Point::mm(3.0, 3.0),
            Point::mm(5.0, 5.0),
        ]));
        assert_eq!(
            board.validate(),
            Err(BoardValidationError::DegeneratePolygon {
                subject: "cutout[0]".into(),
                vertex_count: 3,
            })
        );
    }

    #[test]
    fn validation_design_rule_invariants() {
        // Zero clearance and zero edge_clearance are allowed.
        let mut board = minimal_valid_board();
        board.rules.clearance = Nm::ZERO;
        board.rules.edge_clearance = Nm::ZERO;
        assert_eq!(board.validate(), Ok(()));

        // trace_width <= 0.
        for bad in [Nm::ZERO, Nm(-1)] {
            let mut board = minimal_valid_board();
            board.rules.trace_width = bad;
            assert_eq!(
                board.validate(),
                Err(BoardValidationError::InvalidDesignRule {
                    field: "trace_width",
                    value: bad,
                })
            );
        }

        // clearance < 0.
        let mut board = minimal_valid_board();
        board.rules.clearance = Nm(-1);
        assert_eq!(
            board.validate(),
            Err(BoardValidationError::InvalidDesignRule {
                field: "clearance",
                value: Nm(-1),
            })
        );

        // via_diameter <= 0.
        for bad in [Nm::ZERO, Nm(-1)] {
            let mut board = minimal_valid_board();
            board.rules.via_diameter = bad;
            assert_eq!(
                board.validate(),
                Err(BoardValidationError::InvalidDesignRule {
                    field: "via_diameter",
                    value: bad,
                })
            );
        }

        // via_drill <= 0.
        for bad in [Nm::ZERO, Nm(-1)] {
            let mut board = minimal_valid_board();
            board.rules.via_drill = bad;
            assert_eq!(
                board.validate(),
                Err(BoardValidationError::InvalidDesignRule {
                    field: "via_drill",
                    value: bad,
                })
            );
        }

        // via_drill >= via_diameter (both equal and strictly greater).
        for drill in [board.rules.via_diameter, board.rules.via_diameter + Nm(1)] {
            let mut board = minimal_valid_board();
            board.rules.via_drill = drill;
            assert_eq!(
                board.validate(),
                Err(BoardValidationError::ViaDrillNotSmallerThanDiameter {
                    via_drill: drill,
                    via_diameter: board.rules.via_diameter,
                })
            );
        }

        // edge_clearance < 0.
        let mut board = minimal_valid_board();
        board.rules.edge_clearance = Nm(-1);
        assert_eq!(
            board.validate(),
            Err(BoardValidationError::InvalidDesignRule {
                field: "edge_clearance",
                value: Nm(-1),
            })
        );
    }

    #[test]
    fn validation_net_invariants_and_neckdown_overrides() {
        // Neckdown overrides smaller than global defaults and zero clearance are allowed.
        let mut board = minimal_valid_board();
        board.nets[0].trace_width = Some(Nm::from_um(100));
        board.nets[0].clearance = Some(Nm::ZERO);
        assert_eq!(board.validate(), Ok(()));

        // Duplicate NetId.
        let mut board = minimal_valid_board();
        board.nets.push(Net::new(NetId(1), "DUP"));
        assert_eq!(
            board.validate(),
            Err(BoardValidationError::DuplicateNetId { net: NetId(1) })
        );

        // Per-net trace_width <= 0.
        for bad in [Nm::ZERO, Nm(-1)] {
            let mut board = minimal_valid_board();
            board.nets[0].trace_width = Some(bad);
            assert_eq!(
                board.validate(),
                Err(BoardValidationError::InvalidNetRule {
                    net: NetId(1),
                    net_name: "SIG1".into(),
                    field: "trace_width",
                    value: bad,
                })
            );
        }

        // Per-net clearance < 0.
        let mut board = minimal_valid_board();
        board.nets[0].clearance = Some(Nm(-1));
        assert_eq!(
            board.validate(),
            Err(BoardValidationError::InvalidNetRule {
                net: NetId(1),
                net_name: "SIG1".into(),
                field: "clearance",
                value: Nm(-1),
            })
        );
    }

    #[test]
    fn validation_pad_invariants_npth_and_shapes() {
        // Duplicate PadId.
        let mut board = minimal_valid_board();
        let dup = board.pads[0].clone();
        board.pads.push(dup);
        assert_eq!(
            board.validate(),
            Err(BoardValidationError::DuplicatePadId { pad: PadId(1) })
        );

        // Unknown pad net.
        let mut board = minimal_valid_board();
        board.pads[0].net = Some(NetId(99));
        assert_eq!(
            board.validate(),
            Err(BoardValidationError::UnknownPadNet {
                pad: "U1.1".into(),
                net: NetId(99),
            })
        );

        // Empty pad LayerSet::Some.
        let mut board = minimal_valid_board();
        board.pads[0].layers = LayerSet::Some(vec![]);
        assert_eq!(
            board.validate(),
            Err(BoardValidationError::EmptyPadLayers { pad: "U1.1".into() })
        );

        // Unknown pad layer in Single and Some.
        for layers in [
            LayerSet::Single(LayerId(5)),
            LayerSet::Some(vec![LayerId::TOP, LayerId(5)]),
        ] {
            let mut board = minimal_valid_board();
            board.pads[0].layers = layers;
            assert_eq!(
                board.validate(),
                Err(BoardValidationError::UnknownPadLayer {
                    pad: "U1.1".into(),
                    layer: LayerId(5),
                })
            );
        }

        // Valid LayerSet::Some and LayerSet::All.
        for layers in [
            LayerSet::Some(vec![LayerId::TOP, LayerId::BOTTOM]),
            LayerSet::All,
        ] {
            let mut board = minimal_valid_board();
            board.pads[0].layers = layers;
            assert_eq!(board.validate(), Ok(()));
        }

        // Invalid pad shapes across all PadShape variants (both zero and negative dimensions).
        let invalid_shapes = [
            PadShape::Circle { diameter: Nm::ZERO },
            PadShape::Circle { diameter: Nm(-1) },
            PadShape::Rect {
                width: Nm::ZERO,
                height: Nm(100),
            },
            PadShape::Rect {
                width: Nm(-1),
                height: Nm(100),
            },
            PadShape::Rect {
                width: Nm(100),
                height: Nm::ZERO,
            },
            PadShape::Rect {
                width: Nm(100),
                height: Nm(-1),
            },
            PadShape::Oval {
                width: Nm::ZERO,
                height: Nm(100),
            },
            PadShape::Oval {
                width: Nm(-1),
                height: Nm(100),
            },
            PadShape::Oval {
                width: Nm(100),
                height: Nm::ZERO,
            },
            PadShape::Oval {
                width: Nm(100),
                height: Nm(-1),
            },
            PadShape::RoundRect {
                width: Nm::ZERO,
                height: Nm(100),
                corner_radius: Nm::ZERO,
            },
            PadShape::RoundRect {
                width: Nm(-1),
                height: Nm(100),
                corner_radius: Nm::ZERO,
            },
            PadShape::RoundRect {
                width: Nm(100),
                height: Nm::ZERO,
                corner_radius: Nm::ZERO,
            },
            PadShape::RoundRect {
                width: Nm(100),
                height: Nm(-1),
                corner_radius: Nm::ZERO,
            },
            PadShape::RoundRect {
                width: Nm(1000),
                height: Nm(2000),
                corner_radius: Nm(-1),
            },
            // corner_radius > min(w, h) / 2 for both w < h and h < w (odd and even).
            PadShape::RoundRect {
                width: Nm(1001),
                height: Nm(2000),
                corner_radius: Nm(501),
            },
            PadShape::RoundRect {
                width: Nm(2000),
                height: Nm(1000),
                corner_radius: Nm(501),
            },
            PadShape::RoundRect {
                width: Nm(1000),
                height: Nm(2000),
                corner_radius: Nm(600),
            },
        ];
        for shape in invalid_shapes {
            let mut board = minimal_valid_board();
            board.pads[0].shape = shape;
            assert!(
                matches!(
                    board.validate(),
                    Err(BoardValidationError::InvalidPadShape { ref pad, .. }) if pad == "U1.1"
                ),
                "expected InvalidPadShape for {shape:?}"
            );
        }

        // Valid RoundRect boundaries (corner_radius == 0, == min(w, h)/2 for odd/even, w<h and h<w).
        for shape in [
            PadShape::Rect {
                width: Nm(1000),
                height: Nm(2000),
            },
            PadShape::Oval {
                width: Nm(1000),
                height: Nm(2000),
            },
            PadShape::RoundRect {
                width: Nm(1000),
                height: Nm(2000),
                corner_radius: Nm::ZERO,
            },
            PadShape::RoundRect {
                width: Nm(1000),
                height: Nm(2000),
                corner_radius: Nm(200),
            },
            PadShape::RoundRect {
                width: Nm(1001),
                height: Nm(2000),
                corner_radius: Nm(500),
            },
            PadShape::RoundRect {
                width: Nm(2000),
                height: Nm(1000),
                corner_radius: Nm(500),
            },
        ] {
            let mut board = minimal_valid_board();
            board.pads[0].shape = shape;
            assert_eq!(board.validate(), Ok(()), "expected Ok for {shape:?}");
        }

        // NPTH mounting hole (drill == diameter) is explicitly allowed.
        let mut board = minimal_valid_board();
        board.pads[0].net = None;
        board.pads[0].layers = LayerSet::All;
        board.pads[0].shape = PadShape::Circle {
            diameter: Nm::from_mm(3.2),
        };
        board.pads[0].drill = Some(Nm::from_mm(3.2));
        assert_eq!(board.validate(), Ok(()));

        // Non-positive pad drill is rejected.
        for bad in [Nm::ZERO, Nm(-1)] {
            let mut board = minimal_valid_board();
            board.pads[0].drill = Some(bad);
            assert_eq!(
                board.validate(),
                Err(BoardValidationError::InvalidPadDrill {
                    pad: "U1.1".into(),
                    drill: bad,
                })
            );
        }

        // Pad rotation bounds: [0, 360_000).
        for ok_rot in [0, 90_000, 359_999] {
            let mut board = minimal_valid_board();
            board.pads[0].rotation_mdeg = ok_rot;
            assert_eq!(board.validate(), Ok(()));
        }
        for bad_rot in [-1, 360_000] {
            let mut board = minimal_valid_board();
            board.pads[0].rotation_mdeg = bad_rot;
            assert_eq!(
                board.validate(),
                Err(BoardValidationError::InvalidPadRotation {
                    pad: "U1.1".into(),
                    rotation_mdeg: bad_rot,
                })
            );
        }
    }

    #[test]
    fn validation_keepout_invariants() {
        // Valid rectangular and polygonal keepouts (All, Single, Some).
        for layers in [
            LayerSet::All,
            LayerSet::Single(LayerId::TOP),
            LayerSet::Some(vec![LayerId::TOP, LayerId::BOTTOM]),
        ] {
            let mut board = minimal_valid_board();
            let poly = triangle(
                Point::mm(6.0, 2.0),
                Point::mm(10.0, 2.0),
                Point::mm(6.0, 6.0),
            );
            board.keepouts.push(Keepout {
                name: "KO1".into(),
                rect: poly.bbox().unwrap(),
                polygon: Some(poly),
                layers,
                restrictions: KeepoutRestrictions::ALL,
            });
            assert_eq!(board.validate(), Ok(()));
        }

        // Empty keepout LayerSet::Some.
        let mut board = minimal_valid_board();
        board.keepouts.push(Keepout {
            name: "KO_EMPTY".into(),
            rect: Rect::from_mm(6.0, 2.0, 10.0, 6.0),
            polygon: None,
            layers: LayerSet::Some(vec![]),
            restrictions: KeepoutRestrictions::ALL,
        });
        assert_eq!(
            board.validate(),
            Err(BoardValidationError::EmptyKeepoutLayers {
                keepout: "KO_EMPTY".into(),
            })
        );

        // Empty keepout restrictions (all flags false).
        let mut board = minimal_valid_board();
        board.keepouts.push(Keepout {
            name: "KO_NO_FLAGS".into(),
            rect: Rect::from_mm(6.0, 2.0, 10.0, 6.0),
            polygon: None,
            layers: LayerSet::All,
            restrictions: KeepoutRestrictions {
                tracks: false,
                vias: false,
                copper_pours: false,
            },
        });
        assert_eq!(
            board.validate(),
            Err(BoardValidationError::EmptyKeepoutRestrictions {
                keepout: "KO_NO_FLAGS".into(),
            })
        );

        // Unknown keepout layer (Single and Some).
        for layers in [
            LayerSet::Single(LayerId(9)),
            LayerSet::Some(vec![LayerId::TOP, LayerId(9)]),
        ] {
            let mut board = minimal_valid_board();
            board.keepouts.push(Keepout {
                name: "KO_UNK".into(),
                rect: Rect::from_mm(6.0, 2.0, 10.0, 6.0),
                polygon: None,
                layers,
                restrictions: KeepoutRestrictions::ALL,
            });
            assert_eq!(
                board.validate(),
                Err(BoardValidationError::UnknownKeepoutLayer {
                    keepout: "KO_UNK".into(),
                    layer: LayerId(9),
                })
            );
        }

        // Non-positive keepout rect (zero and inverted width/height).
        for (min, max) in [
            (Point::nm(0, 0), Point::nm(0, 10)),
            (Point::nm(0, 0), Point::nm(10, 0)),
            (Point::nm(10, 0), Point::nm(5, 10)),
            (Point::nm(0, 10), Point::nm(10, 5)),
        ] {
            let mut board = minimal_valid_board();
            let rect = Rect { min, max };
            board.keepouts.push(Keepout {
                name: "KO_BAD_RECT".into(),
                rect,
                polygon: None,
                layers: LayerSet::All,
                restrictions: KeepoutRestrictions::ALL,
            });
            assert_eq!(
                board.validate(),
                Err(BoardValidationError::InvalidKeepoutRect {
                    keepout: "KO_BAD_RECT".into(),
                    width: rect.width(),
                    height: rect.height(),
                })
            );
        }

        // Degenerate keepout polygon.
        let mut board = minimal_valid_board();
        board.keepouts.push(Keepout {
            name: "KO_DEGEN".into(),
            rect: Rect::from_mm(6.0, 2.0, 10.0, 6.0),
            polygon: Some(Polygon::new(vec![
                Point::mm(6.0, 2.0),
                Point::mm(8.0, 4.0),
                Point::mm(10.0, 6.0),
            ])),
            layers: LayerSet::All,
            restrictions: KeepoutRestrictions::ALL,
        });
        assert_eq!(
            board.validate(),
            Err(BoardValidationError::DegeneratePolygon {
                subject: "keepout 'KO_DEGEN'".into(),
                vertex_count: 3,
            })
        );

        // Keepout rect does not enclose polygon bbox.
        let mut board = minimal_valid_board();
        board.keepouts.push(Keepout {
            name: "KO_MISMATCH".into(),
            rect: Rect::from_mm(6.0, 2.0, 9.0, 6.0),
            polygon: Some(triangle(
                Point::mm(6.0, 2.0),
                Point::mm(10.0, 2.0),
                Point::mm(6.0, 6.0),
            )),
            layers: LayerSet::All,
            restrictions: KeepoutRestrictions::ALL,
        });
        assert_eq!(
            board.validate(),
            Err(BoardValidationError::KeepoutRectDoesNotEnclosePolygon {
                keepout: "KO_MISMATCH".into(),
            })
        );
    }

    #[test]
    fn validation_zone_invariants() {
        let valid_poly = Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 9.0));

        // Valid zone with zero clearance is allowed.
        let mut board = minimal_valid_board();
        board.zones.push(ZoneOutline::new(
            NetId(1),
            LayerId::BOTTOM,
            valid_poly.clone(),
            Nm::ZERO,
        ));
        assert_eq!(board.validate(), Ok(()));

        // Unknown zone net.
        let mut board = minimal_valid_board();
        board.zones.push(ZoneOutline::new(
            NetId(42),
            LayerId::BOTTOM,
            valid_poly.clone(),
            Nm::from_um(200),
        ));
        assert_eq!(
            board.validate(),
            Err(BoardValidationError::UnknownZoneNet {
                index: 0,
                net: NetId(42),
            })
        );

        // Unknown zone layer.
        let mut board = minimal_valid_board();
        board.zones.push(ZoneOutline::new(
            NetId(1),
            LayerId(7),
            valid_poly.clone(),
            Nm::from_um(200),
        ));
        assert_eq!(
            board.validate(),
            Err(BoardValidationError::UnknownZoneLayer {
                index: 0,
                layer: LayerId(7),
            })
        );

        // Negative zone clearance.
        let mut board = minimal_valid_board();
        board.zones.push(ZoneOutline::new(
            NetId(1),
            LayerId::BOTTOM,
            valid_poly.clone(),
            Nm(-1),
        ));
        assert_eq!(
            board.validate(),
            Err(BoardValidationError::InvalidZoneClearance {
                index: 0,
                clearance: Nm(-1),
            })
        );

        // Invalid min_thickness (<= 0), thermal_gap (< 0), thermal_bridge_width (<= 0).
        let mut board = minimal_valid_board();
        let mut bad_mt = ZoneOutline::new(
            NetId(1),
            LayerId::BOTTOM,
            valid_poly.clone(),
            Nm::from_um(200),
        );
        bad_mt.min_thickness = Nm::ZERO;
        board.zones.push(bad_mt);
        assert_eq!(
            board.validate(),
            Err(BoardValidationError::InvalidZoneRule {
                index: 0,
                field: "min_thickness",
                value: Nm::ZERO,
            })
        );

        let mut board = minimal_valid_board();
        let mut bad_tg = ZoneOutline::new(
            NetId(1),
            LayerId::BOTTOM,
            valid_poly.clone(),
            Nm::from_um(200),
        );
        bad_tg.thermal_gap = Nm(-1);
        board.zones.push(bad_tg);
        assert_eq!(
            board.validate(),
            Err(BoardValidationError::InvalidZoneRule {
                index: 0,
                field: "thermal_gap",
                value: Nm(-1),
            })
        );

        let mut board = minimal_valid_board();
        let mut bad_tbw = ZoneOutline::new(
            NetId(1),
            LayerId::BOTTOM,
            valid_poly.clone(),
            Nm::from_um(200),
        );
        bad_tbw.thermal_bridge_width = Nm::ZERO;
        board.zones.push(bad_tbw);
        assert_eq!(
            board.validate(),
            Err(BoardValidationError::InvalidZoneRule {
                index: 0,
                field: "thermal_bridge_width",
                value: Nm::ZERO,
            })
        );

        // Zero thermal_gap is valid.
        let mut board = minimal_valid_board();
        let mut zero_tg = ZoneOutline::new(NetId(1), LayerId::BOTTOM, valid_poly, Nm::from_um(200));
        zero_tg.thermal_gap = Nm::ZERO;
        board.zones.push(zero_tg);
        assert_eq!(board.validate(), Ok(()));

        // Degenerate zone outline polygon.
        let mut board = minimal_valid_board();
        board.zones.push(ZoneOutline::new(
            NetId(1),
            LayerId::BOTTOM,
            Polygon::new(vec![Point::mm(1.0, 1.0), Point::mm(5.0, 1.0)]),
            Nm::from_um(200),
        ));
        assert_eq!(
            board.validate(),
            Err(BoardValidationError::DegeneratePolygon {
                subject: "zone[0]".into(),
                vertex_count: 2,
            })
        );
    }

    #[test]
    fn layer_role_and_zone_outline_kicad_defaults() {
        let sig = Layer::new(LayerId::TOP, "F.Cu");
        assert_eq!(sig.role, LayerRole::Signal);
        assert_eq!(LayerRole::default(), LayerRole::Signal);

        let pwr = Layer::with_role(LayerId(1), "In1.Cu", LayerRole::Power);
        assert_eq!(pwr.role, LayerRole::Power);

        let poly = Polygon::from_rect(Rect::from_mm(1.0, 1.0, 9.0, 9.0));
        let zone = ZoneOutline::new(NetId(1), LayerId::BOTTOM, poly, Nm::from_um(200));
        assert_eq!(zone.priority, 0);
        assert_eq!(zone.pad_connection, PadConnection::Thermal);
        assert_eq!(zone.min_thickness, Nm::from_um(250));
        assert_eq!(zone.thermal_gap, Nm::from_um(500));
        assert_eq!(zone.thermal_bridge_width, Nm::from_um(500));
        assert_eq!(zone.island_removal, IslandRemoval::Always);
    }

    #[test]
    fn validation_error_display_is_direct_and_unprefixed() {
        let variants = [
            BoardValidationError::EmptyLayers,
            BoardValidationError::TooManyLayers { count: 256 },
            BoardValidationError::DuplicateLayerId { layer: LayerId(0) },
            BoardValidationError::UnsortedLayerIds {
                prev: LayerId(1),
                current: LayerId(0),
            },
            BoardValidationError::InvalidOutline {
                width: Nm::ZERO,
                height: Nm::from_mm(10.0),
            },
            BoardValidationError::OutlineDoesNotEnclosePolygon,
            BoardValidationError::DegeneratePolygon {
                subject: "outline_polygon".into(),
                vertex_count: 2,
            },
            BoardValidationError::InvalidDesignRule {
                field: "trace_width",
                value: Nm::ZERO,
            },
            BoardValidationError::ViaDrillNotSmallerThanDiameter {
                via_drill: Nm::from_mm(0.6),
                via_diameter: Nm::from_mm(0.6),
            },
            BoardValidationError::DuplicateNetId { net: NetId(1) },
            BoardValidationError::InvalidNetRule {
                net: NetId(1),
                net_name: "SIG1".into(),
                field: "clearance",
                value: Nm(-1),
            },
            BoardValidationError::DuplicatePadId { pad: PadId(1) },
            BoardValidationError::UnknownPadNet {
                pad: "U1.1".into(),
                net: NetId(9),
            },
            BoardValidationError::EmptyPadLayers { pad: "U1.1".into() },
            BoardValidationError::UnknownPadLayer {
                pad: "U1.1".into(),
                layer: LayerId(5),
            },
            BoardValidationError::PadOutsideOutline {
                pad: "U1.1".into(),
                position: Point::mm(30.0, 5.0),
            },
            BoardValidationError::InvalidPadShape {
                pad: "U1.1".into(),
                reason: "circle diameter must be positive",
            },
            BoardValidationError::InvalidPadDrill {
                pad: "U1.1".into(),
                drill: Nm::ZERO,
            },
            BoardValidationError::InvalidPadRotation {
                pad: "U1.1".into(),
                rotation_mdeg: 360_000,
            },
            BoardValidationError::EmptyKeepoutLayers {
                keepout: "KO1".into(),
            },
            BoardValidationError::UnknownKeepoutLayer {
                keepout: "KO1".into(),
                layer: LayerId(5),
            },
            BoardValidationError::InvalidKeepoutRect {
                keepout: "KO1".into(),
                width: Nm::ZERO,
                height: Nm::from_mm(2.0),
            },
            BoardValidationError::KeepoutRectDoesNotEnclosePolygon {
                keepout: "KO1".into(),
            },
            BoardValidationError::UnknownZoneNet {
                index: 0,
                net: NetId(9),
            },
            BoardValidationError::UnknownZoneLayer {
                index: 0,
                layer: LayerId(5),
            },
            BoardValidationError::InvalidZoneClearance {
                index: 0,
                clearance: Nm(-1),
            },
        ];
        for err in variants {
            let msg = err.to_string();
            assert!(!msg.is_empty(), "empty Display for {err:?}");
            assert!(
                !msg.starts_with("invalid board:"),
                "Display should not include 'invalid board:' prefix: {msg}"
            );
        }
    }

    #[test]
    fn board_net_lookup_handles_dense_zero_based_sparse_out_of_order_and_missing_ids() {
        // Dense 1-based (BoardBuilder default)
        let mut builder = Board::builder("dense", Rect::from_mm(0.0, 0.0, 10.0, 10.0));
        let n1 = builder.add_net("N1");
        let n2 = builder.add_net("N2");
        let n3 = builder.add_net("N3");
        let dense = builder.build();
        assert_eq!(dense.net(n1).map(|n| n.name.as_str()), Some("N1"));
        assert_eq!(dense.net(n2).map(|n| n.name.as_str()), Some("N2"));
        assert_eq!(dense.net(n3).map(|n| n.name.as_str()), Some("N3"));
        assert_eq!(dense.net(NetId(0)), None);
        assert_eq!(dense.net(NetId(4)), None);
        assert_eq!(dense.net(NetId(u32::MAX)), None);

        // 0-based NetIds
        let mut zero_based = minimal_valid_board();
        zero_based.nets = vec![Net::new(NetId(0), "ZERO"), Net::new(NetId(1), "ONE")];
        assert_eq!(
            zero_based.net(NetId(0)).map(|n| n.name.as_str()),
            Some("ZERO")
        );
        assert_eq!(
            zero_based.net(NetId(1)).map(|n| n.name.as_str()),
            Some("ONE")
        );
        assert_eq!(zero_based.net(NetId(2)), None);

        // Sparse NetIds
        let mut sparse = minimal_valid_board();
        sparse.nets = vec![
            Net::new(NetId(1), "FIRST"),
            Net::new(NetId(10), "TEN"),
            Net::new(NetId(1000), "THOUSAND"),
        ];
        assert_eq!(sparse.net(NetId(1)).map(|n| n.name.as_str()), Some("FIRST"));
        assert_eq!(sparse.net(NetId(10)).map(|n| n.name.as_str()), Some("TEN"));
        assert_eq!(
            sparse.net(NetId(1000)).map(|n| n.name.as_str()),
            Some("THOUSAND")
        );
        assert_eq!(sparse.net(NetId(2)), None);
        assert_eq!(sparse.net(NetId(500)), None);

        // Out-of-order NetIds (fast path index points to a different NetId, must fall back)
        let mut reordered = minimal_valid_board();
        reordered.nets = vec![
            Net::new(NetId(3), "THREE"),
            Net::new(NetId(1), "ONE"),
            Net::new(NetId(2), "TWO"),
        ];
        assert_eq!(
            reordered.net(NetId(1)).map(|n| n.name.as_str()),
            Some("ONE")
        );
        assert_eq!(
            reordered.net(NetId(2)).map(|n| n.name.as_str()),
            Some("TWO")
        );
        assert_eq!(
            reordered.net(NetId(3)).map(|n| n.name.as_str()),
            Some("THREE")
        );
        assert_eq!(reordered.net(NetId(4)), None);
    }

    #[test]
    fn design_rules_default_disallows_blind_buried_vias() {
        let rules = DesignRules::default();
        assert!(!rules.allow_blind_buried_vias);
        assert!(!rules.allow_via_in_pad);
    }

    #[test]
    fn layer_set_and_pad_shape_geometry() {
        let layers = vec![
            Layer::new(LayerId(0), "F.Cu"),
            Layer::new(LayerId(1), "In1.Cu"),
            Layer::new(LayerId(2), "B.Cu"),
        ];
        assert!(LayerSet::Single(LayerId(1)).contains(LayerId(1)));
        assert!(!LayerSet::Single(LayerId(1)).contains(LayerId(0)));
        assert!(LayerSet::All.contains(LayerId(2)));
        assert!(LayerSet::Some(vec![LayerId(0), LayerId(2)]).contains(LayerId(2)));
        assert!(!LayerSet::Some(vec![LayerId(0), LayerId(2)]).contains(LayerId(1)));

        assert!(LayerSet::Single(LayerId(1)).intersects(&LayerSet::All, &layers));
        assert!(!LayerSet::Single(LayerId(0)).intersects(&LayerSet::Single(LayerId(2)), &layers));
        assert!(
            LayerSet::Some(vec![LayerId(1)])
                .intersects(&LayerSet::Some(vec![LayerId(1), LayerId(2)]), &layers)
        );

        let center = Point::mm(10.0, 20.0);
        let rect_shape = PadShape::Rect {
            width: Nm::from_mm(4.0),
            height: Nm::from_mm(2.0),
        };
        assert_eq!(
            rect_shape.bbox(center),
            Rect::from_mm(8.0, 19.0, 12.0, 21.0)
        );
        // 90 deg and 270 deg rotations swap width and height exactly.
        assert_eq!(
            rect_shape.rotated_bbox(center, 90_000),
            Rect::from_mm(9.0, 18.0, 11.0, 22.0)
        );
        assert_eq!(
            rect_shape.rotated_bbox(center, 270_000),
            Rect::from_mm(9.0, 18.0, 11.0, 22.0)
        );
        // 180 deg rotation preserves exact unrotated bbox without cos/sin rounding noise.
        assert_eq!(
            rect_shape.rotated_bbox(center, 180_000),
            rect_shape.bbox(center)
        );
        // 30 deg rotation: w*cos(30) + h*sin(30) = 4*0.8660254 + 2*0.5 = 4.4641016mm,
        // w*sin(30) + h*cos(30) = 4*0.5 + 2*0.8660254 = 3.7320508mm.
        let r30 = rect_shape.rotated_bbox(center, 30_000);
        assert!((r30.width().as_mm() - 4.464102).abs() < 1e-4);
        assert!((r30.height().as_mm() - 3.732051).abs() < 1e-4);
        // 360 deg wraps to unrotated bbox.
        assert_eq!(
            rect_shape.rotated_bbox(center, 360_000),
            rect_shape.bbox(center)
        );

        // Bounding radius: sqrt(2^2 + 1^2) = sqrt(5) mm for 4x2 rect; 1.5 mm for 3 mm circle.
        assert!((rect_shape.bounding_radius_nm() - (5.0_f64).sqrt() * 1_000_000.0).abs() < 1.0);
        let circle = PadShape::Circle {
            diameter: Nm::from_mm(3.0),
        };
        assert!((circle.bounding_radius_nm() - 1_500_000.0).abs() < 1.0);
    }

    #[test]
    fn pad_accessors_and_board_builder_helpers() {
        let mut b = BoardBuilder::new("helpers", Rect::from_mm(0.0, 0.0, 20.0, 10.0)).layers(4);
        let n1 = b.add_net("SIG");
        let n2 = b.add_net_with_rules("PWR", Some(Nm::from_mm(0.5)), Some(Nm::from_mm(0.35)));
        assert_eq!(n1, NetId(1));
        assert_eq!(n2, NetId(2));

        let p_smd = b.add_smd_rect_pad(
            "U1.1",
            Point::mm(2.0, 2.0),
            Nm::from_mm(1.2),
            Nm::from_mm(0.6),
            LayerId::TOP,
            Some(n1),
        );
        let p_tht = b.add_tht_pad(
            "J1.1",
            Point::mm(10.0, 5.0),
            Nm::from_mm(1.6),
            Nm::from_mm(0.8),
            Some(n2),
        );
        let p_rot = b.add_pad(
            "U1.2",
            Point::mm(4.0, 2.0),
            PadShape::Rect {
                width: Nm::from_mm(2.0),
                height: Nm::from_mm(1.0),
            },
            45_000,
            LayerSet::Single(LayerId::TOP),
            Some(n1),
            None,
        );
        assert_eq!(p_smd, PadId(1));
        assert_eq!(p_tht, PadId(2));
        assert_eq!(p_rot, PadId(3));

        b.add_keepout("KO1", Rect::from_mm(6.0, 1.0, 8.0, 3.0), LayerSet::All);
        b.add_polygon_keepout(
            "KO_TRI",
            Polygon::new(vec![
                Point::mm(12.0, 1.0),
                Point::mm(15.0, 1.0),
                Point::mm(13.0, 4.0),
            ]),
            LayerSet::Single(LayerId::TOP),
        );
        b.add_zone(
            n2,
            LayerId::BOTTOM,
            Polygon::from_rect(Rect::from_mm(1.0, 1.0, 19.0, 9.0)),
            Nm::from_mm(0.25),
        );
        b.add_cutout(Polygon::from_rect(Rect::from_mm(16.0, 6.0, 18.0, 8.0)));

        let board = b.build();
        assert_eq!(
            board
                .layers
                .iter()
                .map(|l| l.name.as_str())
                .collect::<Vec<_>>(),
            vec!["F.Cu", "In1.Cu", "In2.Cu", "B.Cu"]
        );
        assert!(board.pads[0].is_smd());
        assert!(!board.pads[1].is_smd());
        assert!((board.pads[2].rotation_deg() - 45.0).abs() < 1e-9);
        assert!((board.pads[2].rotation_rad() - std::f64::consts::FRAC_PI_4).abs() < 1e-9);
        assert_eq!(board.pads[0].bbox(), Rect::from_mm(1.4, 1.7, 2.6, 2.3));
        assert_eq!(board.keepouts.len(), 2);
        assert!(board.keepouts[0].polygon.is_none());
        assert!(board.keepouts[1].polygon.is_some());
        assert_eq!(board.zones.len(), 1);
        assert_eq!(board.effective_trace_width(n1), board.rules.trace_width);
        assert_eq!(board.effective_trace_width(n2), Nm::from_mm(0.5));
        assert_eq!(
            board.effective_clearance(Some(n1), None),
            board.rules.clearance
        );
        assert_eq!(
            board.effective_clearance(Some(n1), Some(n2)),
            Nm::from_mm(0.35)
        );
        assert!(board.contains_point(Point::mm(5.0, 5.0)));
        assert!(!board.contains_point(Point::mm(17.0, 7.0))); // inside cutout
        assert!(!board.contains_point(Point::mm(25.0, 5.0))); // outside outline
    }

    #[test]
    fn top_and_bottom_layer_follow_stackup_order() {
        let outline = Rect::from_mm(0.0, 0.0, 10.0, 10.0);

        let one = Board::builder("one", outline).layers(1).build();
        assert_eq!(one.top_layer(), Some(LayerId(0)));
        assert_eq!(one.bottom_layer(), Some(LayerId(0)));

        let two = Board::builder("two", outline).layers(2).build();
        assert_eq!(two.top_layer(), Some(LayerId::TOP));
        assert_eq!(two.bottom_layer(), Some(LayerId::BOTTOM));

        let four = Board::builder("four", outline).layers(4).build();
        assert_eq!(four.top_layer(), Some(LayerId(0)));
        assert_eq!(four.bottom_layer(), Some(LayerId(3)));

        let custom = Board::builder("custom", outline)
            .custom_layers(vec![
                Layer::new(LayerId(1), "F.Cu"),
                Layer::new(LayerId(4), "In1.Cu"),
                Layer::new(LayerId(7), "B.Cu"),
            ])
            .build();
        assert_eq!(custom.top_layer(), Some(LayerId(1)));
        assert_eq!(custom.bottom_layer(), Some(LayerId(7)));

        let empty = Board::builder("empty", outline).layers(0).build();
        assert_eq!(empty.top_layer(), None);
        assert_eq!(empty.bottom_layer(), None);
    }

    #[test]
    fn keepout_restrictions_any_checks_each_flag_independently() {
        let none = KeepoutRestrictions {
            tracks: false,
            vias: false,
            copper_pours: false,
        };
        assert!(!none.any());
        assert!(
            KeepoutRestrictions {
                tracks: true,
                vias: false,
                copper_pours: false,
            }
            .any()
        );
        assert!(
            KeepoutRestrictions {
                tracks: false,
                vias: true,
                copper_pours: false,
            }
            .any()
        );
        assert!(
            KeepoutRestrictions {
                tracks: false,
                vias: false,
                copper_pours: true,
            }
            .any()
        );
        assert!(KeepoutRestrictions::ALL.any());
    }

    #[test]
    fn drc_floor_helpers_and_three_tier_width_and_tighter_clearance() {
        let mut b = Board::builder("floors", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let n_default = b.add_net("DEFAULT_NET");
        let n_power = b.add_net_with_rules("PWR", Some(Nm::from_mm(0.5)), Some(Nm::from_mm(0.3)));
        let n_tight_a = b.add_net_with_rules("TIGHT_A", None, Some(Nm::from_mm(0.12)));
        let n_tight_b = b.add_net_with_rules("TIGHT_B", None, Some(Nm::from_mm(0.15)));
        let n_below_floor = b.add_net_with_rules("BELOW", None, Some(Nm::from_mm(0.05)));
        let mut board = b.build();

        // With floors unset (None), effective floors equal Routing Targets.
        assert_eq!(board.rules.effective_min_trace_width(), Nm::from_um(250));
        assert_eq!(board.rules.effective_min_clearance(), Nm::from_um(200));
        assert_eq!(board.rules.effective_min_via_diameter(), Nm::from_um(600));
        assert_eq!(board.rules.effective_min_via_drill(), Nm::from_um(300));
        assert_eq!(
            board.rules.effective_min_via_annular_ring(),
            Nm::from_um(150)
        );
        assert_eq!(board.effective_min_trace_width(n_default), Nm::from_um(250));
        assert_eq!(board.effective_min_trace_width(n_power), Nm::from_mm(0.5));
        assert_eq!(
            board.effective_min_trace_width(NetId(999)),
            Nm::from_um(250)
        );
        // Tighter netclass is clamped to global clearance when min_clearance is None.
        assert_eq!(
            board.effective_clearance(Some(n_tight_a), Some(n_tight_b)),
            Nm::from_um(200)
        );

        // Set explicit DRC Floors below Routing Targets.
        board.rules.min_trace_width = Some(Nm::from_mm(0.15));
        board.rules.min_clearance = Some(Nm::from_mm(0.10));
        board.rules.min_via_diameter = Some(Nm::from_mm(0.45));
        board.rules.min_via_drill = Some(Nm::from_mm(0.20));
        board.rules.min_via_annular_ring = Some(Nm::from_mm(0.10));
        assert!(board.validate().is_ok());

        // Tier 2: rules.min_trace_width applies when net.min_trace_width is None,
        // even when net.trace_width is wider (KiCad Opt target vs Min floor).
        assert_eq!(
            board.effective_min_trace_width(n_default),
            Nm::from_mm(0.15)
        );
        assert_eq!(board.effective_min_trace_width(n_power), Nm::from_mm(0.15));
        assert_eq!(board.effective_trace_width(n_power), Nm::from_mm(0.5));

        // Tier 1: net.min_trace_width overrides rules.min_trace_width.
        board.nets[1].min_trace_width = Some(Nm::from_mm(0.30));
        assert_eq!(board.effective_min_trace_width(n_power), Nm::from_mm(0.30));
        assert!(board.validate().is_ok());

        // Tighter named netclasses at or above rules.min_clearance are honored.
        assert_eq!(
            board.effective_clearance(Some(n_tight_a), Some(n_tight_b)),
            Nm::from_mm(0.15)
        );
        // Below min_clearance is clamped up to min_clearance.
        assert_eq!(
            board.effective_clearance(Some(n_below_floor), Some(n_below_floor)),
            Nm::from_mm(0.10)
        );
        // Against default/unconnected net, Default clearance (0.20mm) wins.
        assert_eq!(
            board.effective_clearance(Some(n_tight_a), Some(n_default)),
            Nm::from_um(200)
        );
        assert_eq!(
            board.effective_clearance(Some(n_tight_a), None),
            Nm::from_um(200)
        );
        // Wider named netclass wins over Default.
        assert_eq!(
            board.effective_clearance(Some(n_power), Some(n_tight_a)),
            Nm::from_mm(0.3)
        );
    }

    #[test]
    fn validate_enforces_drc_floor_invariants_and_permits_kicad_zero_defaults() {
        let base = || Board::builder("valid", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).build();

        // KiCad 7-9 unconstrained 0.0 mm defaults and exact equality (min_* == target) are valid.
        let mut zero_floors = base();
        zero_floors.rules.min_trace_width = Some(Nm::ZERO);
        zero_floors.rules.min_clearance = Some(Nm::ZERO);
        zero_floors.rules.min_via_annular_ring = Some(Nm::ZERO);
        assert!(zero_floors.validate().is_ok());

        let mut eq_floors = base();
        eq_floors.rules.min_trace_width = Some(eq_floors.rules.trace_width);
        eq_floors.rules.min_clearance = Some(eq_floors.rules.clearance);
        eq_floors.rules.min_via_diameter = Some(eq_floors.rules.via_diameter);
        eq_floors.rules.min_via_drill = Some(eq_floors.rules.via_drill);
        eq_floors.rules.min_via_annular_ring = Some(Nm::from_um(150));
        assert!(eq_floors.validate().is_ok());

        // PadShape::max_extent covers all variants.
        assert_eq!(
            PadShape::Circle {
                diameter: Nm::from_mm(1.2)
            }
            .max_extent(),
            Nm::from_mm(1.2)
        );
        assert_eq!(
            PadShape::Rect {
                width: Nm::from_mm(0.8),
                height: Nm::from_mm(1.5)
            }
            .max_extent(),
            Nm::from_mm(1.5)
        );
        assert_eq!(
            PadShape::Oval {
                width: Nm::from_mm(2.0),
                height: Nm::from_mm(1.0)
            }
            .max_extent(),
            Nm::from_mm(2.0)
        );
        assert_eq!(
            PadShape::RoundRect {
                width: Nm::from_mm(1.4),
                height: Nm::from_mm(0.9),
                corner_radius: Nm::from_mm(0.2)
            }
            .max_extent(),
            Nm::from_mm(1.4)
        );

        // min_trace_width > trace_width or < 0 rejected.
        let mut bad = base();
        bad.rules.min_trace_width = Some(Nm::from_mm(0.30));
        assert_eq!(
            bad.validate(),
            Err(BoardValidationError::InvalidDesignRule {
                field: "min_trace_width",
                value: Nm::from_mm(0.30),
            })
        );
        bad.rules.min_trace_width = Some(Nm(-1));
        assert_eq!(
            bad.validate(),
            Err(BoardValidationError::InvalidDesignRule {
                field: "min_trace_width",
                value: Nm(-1),
            })
        );

        // min_clearance > clearance or < 0 rejected.
        let mut bad = base();
        bad.rules.min_clearance = Some(Nm::from_mm(0.25));
        assert_eq!(
            bad.validate(),
            Err(BoardValidationError::InvalidDesignRule {
                field: "min_clearance",
                value: Nm::from_mm(0.25),
            })
        );
        bad.rules.min_clearance = Some(Nm(-1));
        assert_eq!(
            bad.validate(),
            Err(BoardValidationError::InvalidDesignRule {
                field: "min_clearance",
                value: Nm(-1),
            })
        );

        // min_via_diameter <= 0 or > via_diameter rejected.
        let mut bad = base();
        bad.rules.min_via_diameter = Some(Nm::ZERO);
        assert_eq!(
            bad.validate(),
            Err(BoardValidationError::InvalidDesignRule {
                field: "min_via_diameter",
                value: Nm::ZERO,
            })
        );
        bad.rules.min_via_diameter = Some(Nm::from_mm(0.70));
        assert_eq!(
            bad.validate(),
            Err(BoardValidationError::InvalidDesignRule {
                field: "min_via_diameter",
                value: Nm::from_mm(0.70),
            })
        );

        // min_via_drill <= 0 or > via_drill rejected.
        let mut bad = base();
        bad.rules.min_via_drill = Some(Nm::ZERO);
        assert_eq!(
            bad.validate(),
            Err(BoardValidationError::InvalidDesignRule {
                field: "min_via_drill",
                value: Nm::ZERO,
            })
        );
        bad.rules.min_via_drill = Some(Nm::from_mm(0.35));
        assert_eq!(
            bad.validate(),
            Err(BoardValidationError::InvalidDesignRule {
                field: "min_via_drill",
                value: Nm::from_mm(0.35),
            })
        );

        // effective_min_via_drill >= effective_min_via_diameter rejected.
        let mut bad = base();
        bad.rules.min_via_diameter = Some(Nm::from_mm(0.30));
        assert_eq!(
            bad.validate(),
            Err(BoardValidationError::ViaDrillNotSmallerThanDiameter {
                via_drill: Nm::from_mm(0.30),
                via_diameter: Nm::from_mm(0.30),
            })
        );

        // min_via_annular_ring < 0 or > (via_diameter - via_drill) / 2 rejected.
        let mut bad = base();
        bad.rules.min_via_annular_ring = Some(Nm(-1));
        assert_eq!(
            bad.validate(),
            Err(BoardValidationError::InvalidDesignRule {
                field: "min_via_annular_ring",
                value: Nm(-1),
            })
        );
        bad.rules.min_via_annular_ring = Some(Nm::from_mm(0.20)); // target annular is 0.15mm
        assert_eq!(
            bad.validate(),
            Err(BoardValidationError::InvalidDesignRule {
                field: "min_via_annular_ring",
                value: Nm::from_mm(0.20),
            })
        );

        // net.min_trace_width == 0 and == net target are valid; < 0 or > net target rejected.
        let mut b = Board::builder("net_floor", Rect::from_mm(0.0, 0.0, 20.0, 20.0));
        let n1 = b.add_net_with_rules("N1", Some(Nm::from_mm(0.40)), None);
        let mut bad = b.build();
        bad.nets[0].min_trace_width = Some(Nm::ZERO);
        assert!(bad.validate().is_ok());
        bad.nets[0].min_trace_width = Some(Nm::from_mm(0.40));
        assert!(bad.validate().is_ok());
        bad.nets[0].min_trace_width = Some(Nm::from_mm(0.45));
        assert_eq!(
            bad.validate(),
            Err(BoardValidationError::InvalidNetRule {
                net: n1,
                net_name: "N1".to_string(),
                field: "min_trace_width",
                value: Nm::from_mm(0.45),
            })
        );
        bad.nets[0].min_trace_width = Some(Nm(-1));
        assert_eq!(
            bad.validate(),
            Err(BoardValidationError::InvalidNetRule {
                net: n1,
                net_name: "N1".to_string(),
                field: "min_trace_width",
                value: Nm(-1),
            })
        );
    }

    #[test]
    fn pad_shape_min_extent_all_variants() {
        assert_eq!(
            PadShape::Circle {
                diameter: Nm::from_mm(0.8)
            }
            .min_extent(),
            Nm::from_mm(0.8)
        );
        assert_eq!(
            PadShape::Rect {
                width: Nm::from_mm(1.2),
                height: Nm::from_mm(0.3)
            }
            .min_extent(),
            Nm::from_mm(0.3)
        );
        assert_eq!(
            PadShape::Oval {
                width: Nm::from_mm(0.4),
                height: Nm::from_mm(1.0)
            }
            .min_extent(),
            Nm::from_mm(0.4)
        );
        assert_eq!(
            PadShape::RoundRect {
                width: Nm::from_mm(0.9),
                height: Nm::from_mm(0.25),
                corner_radius: Nm::from_mm(0.05)
            }
            .min_extent(),
            Nm::from_mm(0.25)
        );
    }

    #[test]
    fn neckdown_width_ladder_descending_clamped_and_deduped() {
        let mut b =
            Board::builder("ladder", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).rules(DesignRules {
                trace_width: Nm::from_mm(0.25),
                min_trace_width: Some(Nm::from_mm(0.15)),
                ..DesignRules::default()
            });
        let pwr = b.add_net_with_rules("PWR", Some(Nm::from_mm(0.80)), None);
        let pad_mid = b.add_pad(
            "U1.1",
            Point::mm(5.0, 5.0),
            PadShape::Rect {
                width: Nm::from_mm(1.0),
                height: Nm::from_mm(0.40),
            },
            0,
            LayerSet::Single(LayerId(0)),
            Some(pwr),
            None,
        );
        let pad_wide = b.add_pad(
            "U1.2",
            Point::mm(10.0, 5.0),
            PadShape::Circle {
                diameter: Nm::from_mm(1.20),
            },
            0,
            LayerSet::Single(LayerId(0)),
            Some(pwr),
            None,
        );
        let pad_tiny = b.add_pad(
            "U1.3",
            Point::mm(15.0, 5.0),
            PadShape::Rect {
                width: Nm::from_mm(0.60),
                height: Nm::from_mm(0.10),
            },
            0,
            LayerSet::Single(LayerId(0)),
            Some(pwr),
            None,
        );
        let board = b.build();

        let pad = |id: PadId| board.pads.iter().find(|p| p.id == id).unwrap();
        // Standard 4-step ladder: [0.80, 0.40, 0.25, 0.15]
        assert_eq!(
            board.neckdown_width_ladder(pwr, pad(pad_mid)),
            vec![
                Nm::from_mm(0.80),
                Nm::from_mm(0.40),
                Nm::from_mm(0.25),
                Nm::from_mm(0.15),
            ]
        );
        // Pad wider than active_w clamps to active_w and dedups: [0.80, 0.25, 0.15]
        assert_eq!(
            board.neckdown_width_ladder(pwr, pad(pad_wide)),
            vec![Nm::from_mm(0.80), Nm::from_mm(0.25), Nm::from_mm(0.15)]
        );
        // Pad narrower than floor clamps to floor and dedups: [0.80, 0.25, 0.15]
        assert_eq!(
            board.neckdown_width_ladder(pwr, pad(pad_tiny)),
            vec![Nm::from_mm(0.80), Nm::from_mm(0.25), Nm::from_mm(0.15)]
        );
    }

    #[test]
    fn neckdown_width_ladder_zero_floor_falls_back_to_board_trace_width() {
        let mut b = Board::builder("ladder_zero_floor", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).rules(
            DesignRules {
                trace_width: Nm::from_mm(0.25),
                min_trace_width: Some(Nm::ZERO),
                ..DesignRules::default()
            },
        );
        let pwr = b.add_net_with_rules("PWR", Some(Nm::from_mm(0.80)), None);
        let narrow = b.add_net_with_rules("NARROW", Some(Nm::from_mm(0.20)), None);
        let pad_pwr = b.add_pad(
            "U1.1",
            Point::mm(5.0, 5.0),
            PadShape::Rect {
                width: Nm::from_mm(1.0),
                height: Nm::from_mm(0.40),
            },
            0,
            LayerSet::Single(LayerId(0)),
            Some(pwr),
            None,
        );
        let pad_narrow = b.add_pad(
            "U1.2",
            Point::mm(10.0, 5.0),
            PadShape::Rect {
                width: Nm::from_mm(1.0),
                height: Nm::from_mm(0.15),
            },
            0,
            LayerSet::Single(LayerId(0)),
            Some(narrow),
            None,
        );
        let board = b.build();

        let pad = |id: PadId| board.pads.iter().find(|p| p.id == id).unwrap();
        // raw_floor == 0 -> falls back to board.rules.trace_width (0.25mm), never emitting 0nm.
        assert_eq!(
            board.neckdown_width_ladder(pwr, pad(pad_pwr)),
            vec![Nm::from_mm(0.80), Nm::from_mm(0.40), Nm::from_mm(0.25)]
        );
        // When active_w < board.rules.trace_width and raw_floor == 0, clamp floor to active_w.
        assert_eq!(
            board.neckdown_width_ladder(narrow, pad(pad_narrow)),
            vec![Nm::from_mm(0.20)]
        );
    }

    #[test]
    fn validate_rejects_net_trace_width_below_inherited_board_min_trace_width() {
        let mut b = Board::builder("inherited_floor", Rect::from_mm(0.0, 0.0, 20.0, 20.0)).rules(
            DesignRules {
                trace_width: Nm::from_mm(0.25),
                min_trace_width: Some(Nm::from_mm(0.15)),
                ..DesignRules::default()
            },
        );
        let n1 = b.add_net_with_rules("NARROW", Some(Nm::from_mm(0.10)), None);
        let pad_id = b.add_pad(
            "U1.1",
            Point::mm(5.0, 5.0),
            PadShape::Rect {
                width: Nm::from_mm(0.50),
                height: Nm::from_mm(0.20),
            },
            0,
            LayerSet::Single(LayerId(0)),
            Some(n1),
            None,
        );
        let mut board = b.build();

        // Inherited board floor (0.15mm) > net target (0.10mm) with net.min_trace_width == None -> rejected.
        assert_eq!(
            board.validate(),
            Err(BoardValidationError::InvalidNetRule {
                net: n1,
                net_name: "NARROW".to_string(),
                field: "trace_width",
                value: Nm::from_mm(0.10),
            })
        );

        // Defensive clamp in neckdown_width_ladder still works on an unvalidated board.
        let pad = board.pads.iter().find(|p| p.id == pad_id).unwrap();
        assert_eq!(
            board.neckdown_width_ladder(n1, pad),
            vec![Nm::from_mm(0.10)]
        );

        // Exact boundary equality (net.trace_width == board_floor) is valid.
        board.nets[0].trace_width = Some(Nm::from_mm(0.15));
        assert_eq!(board.validate(), Ok(()));

        // Explicit per-net floor below board_floor is valid when net.min_trace_width <= net.trace_width.
        board.nets[0].trace_width = Some(Nm::from_mm(0.10));
        board.nets[0].min_trace_width = Some(Nm::from_mm(0.10));
        assert_eq!(board.validate(), Ok(()));

        // Explicit per-net floor exceeding net target still reports field = "min_trace_width".
        board.nets[0].min_trace_width = Some(Nm::from_mm(0.12));
        assert_eq!(
            board.validate(),
            Err(BoardValidationError::InvalidNetRule {
                net: n1,
                net_name: "NARROW".to_string(),
                field: "min_trace_width",
                value: Nm::from_mm(0.12),
            })
        );

        // When rules.min_trace_width is None, a narrow per-net trace_width is valid.
        board.rules.min_trace_width = None;
        board.nets[0].min_trace_width = None;
        assert_eq!(board.validate(), Ok(()));
    }
}
