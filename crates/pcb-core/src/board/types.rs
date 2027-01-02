use crate::geom::{Point, Polygon, Rect};
use crate::ids::{DiffPairId, LayerId, NetId, PadId};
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
    /// Optional copper foil thickness from the board stackup (e.g., `0.035 mm` = 1 oz).
    pub thickness: Option<Nm>,
}

impl Layer {
    /// Construct a copper layer with the given identifier, name, and default [`LayerRole::Signal`].
    pub fn new(id: LayerId, name: impl Into<String>) -> Self {
        Self {
            id,
            name: name.into(),
            role: LayerRole::Signal,
            thickness: None,
        }
    }

    /// Construct a copper layer with the given identifier, name, and advisory [`LayerRole`].
    pub fn with_role(id: LayerId, name: impl Into<String>, role: LayerRole) -> Self {
        Self {
            id,
            name: name.into(),
            role,
            thickness: None,
        }
    }

    /// Attach a copper foil thickness to this layer definition.
    #[must_use]
    pub const fn with_thickness(mut self, thickness: Nm) -> Self {
        self.thickness = Some(thickness);
        self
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
    /// Preferred **Routing Target** via outer diameter for this net.
    pub via_diameter: Option<Nm>,
    /// Preferred **Routing Target** via drill diameter for this net.
    pub via_drill: Option<Nm>,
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
            via_diameter: None,
            via_drill: None,
        }
    }
}

/// Pad copper geometry (centered on `Pad::copper_center()`, in pad-local unrotated coordinates).
#[derive(Clone, Debug, PartialEq, Eq)]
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
    /// Non-empty list of valid polygons in pad-local unrotated math coordinates
    /// (rotated by `Pad::rotation_mdeg` around `Pad::copper_center()`).
    ///
    /// Represents KiCad `trapezoid` pads (1 polygon), `(clearance convexhull)` custom pads
    /// (1 convex-hull polygon), and `(clearance outline)` custom pads (anchor + primitive
    /// polygon list).
    Polygons(Vec<Polygon>),
}

impl PadShape {
    /// Unrotated bounding rectangle centered on `pos`.
    pub fn bbox(&self, pos: Point) -> Rect {
        match self {
            Self::Circle { diameter } => Rect::from_center_size(pos, *diameter, *diameter),
            Self::Rect { width, height }
            | Self::Oval { width, height }
            | Self::RoundRect { width, height, .. } => Rect::from_center_size(pos, *width, *height),
            Self::Polygons(polys) => {
                let mut min_x = i64::MAX;
                let mut min_y = i64::MAX;
                let mut max_x = i64::MIN;
                let mut max_y = i64::MIN;
                for poly in polys {
                    for v in &poly.vertices {
                        min_x = min_x.min(v.x.0);
                        min_y = min_y.min(v.y.0);
                        max_x = max_x.max(v.x.0);
                        max_y = max_y.max(v.y.0);
                    }
                }
                if min_x > max_x {
                    return Rect::from_center_size(pos, Nm::ZERO, Nm::ZERO);
                }
                Rect::new(
                    Point::nm(pos.x.0 + min_x, pos.y.0 + min_y),
                    Point::nm(pos.x.0 + max_x, pos.y.0 + max_y),
                )
            }
        }
    }

    /// Rotated axis-aligned bounding rectangle around `pos` for CCW `rotation_mdeg`.
    pub fn rotated_bbox(&self, pos: Point, rotation_mdeg: i32) -> Rect {
        let norm = rotation_mdeg.rem_euclid(360_000);
        if norm == 0 {
            return self.bbox(pos);
        }
        match self {
            Self::Circle { diameter } => Rect::from_center_size(pos, *diameter, *diameter),
            Self::Rect { width, height }
            | Self::Oval { width, height }
            | Self::RoundRect { width, height, .. } => {
                if norm == 180_000 {
                    return Rect::from_center_size(pos, *width, *height);
                }
                if norm == 90_000 || norm == 270_000 {
                    return Rect::from_center_size(pos, *height, *width);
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
            Self::Polygons(polys) => {
                let mut min_x = i64::MAX;
                let mut min_y = i64::MAX;
                let mut max_x = i64::MIN;
                let mut max_y = i64::MIN;
                match norm {
                    90_000 => {
                        for poly in polys {
                            for v in &poly.vertices {
                                let rx = -v.y.0;
                                let ry = v.x.0;
                                min_x = min_x.min(rx);
                                min_y = min_y.min(ry);
                                max_x = max_x.max(rx);
                                max_y = max_y.max(ry);
                            }
                        }
                    }
                    180_000 => {
                        for poly in polys {
                            for v in &poly.vertices {
                                let rx = -v.x.0;
                                let ry = -v.y.0;
                                min_x = min_x.min(rx);
                                min_y = min_y.min(ry);
                                max_x = max_x.max(rx);
                                max_y = max_y.max(ry);
                            }
                        }
                    }
                    270_000 => {
                        for poly in polys {
                            for v in &poly.vertices {
                                let rx = v.y.0;
                                let ry = -v.x.0;
                                min_x = min_x.min(rx);
                                min_y = min_y.min(ry);
                                max_x = max_x.max(rx);
                                max_y = max_y.max(ry);
                            }
                        }
                    }
                    _ => {
                        let rad = (norm as f64) * std::f64::consts::PI / 180_000.0;
                        let (sin, cos) = rad.sin_cos();
                        for poly in polys {
                            for v in &poly.vertices {
                                let fx = v.x.0 as f64;
                                let fy = v.y.0 as f64;
                                let rx = fx * cos - fy * sin;
                                let ry = fx * sin + fy * cos;
                                min_x = min_x.min(rx.floor() as i64);
                                min_y = min_y.min(ry.floor() as i64);
                                max_x = max_x.max(rx.ceil() as i64);
                                max_y = max_y.max(ry.ceil() as i64);
                            }
                        }
                    }
                }
                if min_x > max_x {
                    return Rect::from_center_size(pos, Nm::ZERO, Nm::ZERO);
                }
                Rect::new(
                    Point::nm(pos.x.0 + min_x, pos.y.0 + min_y),
                    Point::nm(pos.x.0 + max_x, pos.y.0 + max_y),
                )
            }
        }
    }

    /// Largest unrotated copper dimension (`diameter` for circles, `max(width, height)` otherwise).
    #[inline]
    pub fn max_extent(&self) -> Nm {
        match self {
            Self::Circle { diameter } => *diameter,
            Self::Rect { width, height }
            | Self::Oval { width, height }
            | Self::RoundRect { width, height, .. } => (*width).max(*height),
            Self::Polygons(_) => {
                let bb = self.bbox(Point::ORIGIN);
                bb.width().max(bb.height())
            }
        }
    }

    /// Smallest unrotated copper dimension (`diameter` for circles, `min(width, height)` otherwise).
    #[inline]
    pub fn min_extent(&self) -> Nm {
        match self {
            Self::Circle { diameter } => *diameter,
            Self::Rect { width, height }
            | Self::Oval { width, height }
            | Self::RoundRect { width, height, .. } => (*width).min(*height),
            Self::Polygons(_) => {
                let bb = self.bbox(Point::ORIGIN);
                bb.width().min(bb.height())
            }
        }
    }

    /// Approximate outer radius around the pad-local origin (used for fast bounding checks).
    pub fn bounding_radius_nm(&self) -> f64 {
        match self {
            Self::Circle { diameter } => diameter.half_f64(),
            Self::Rect { width, height }
            | Self::Oval { width, height }
            | Self::RoundRect { width, height, .. } => {
                let hw = width.half_f64();
                let hh = height.half_f64();
                (hw * hw + hh * hh).sqrt()
            }
            Self::Polygons(polys) => {
                let mut max_r2 = 0.0_f64;
                for poly in polys {
                    for v in &poly.vertices {
                        let fx = v.x.0 as f64;
                        let fy = v.y.0 as f64;
                        max_r2 = max_r2.max(fx * fx + fy * fy);
                    }
                }
                max_r2.sqrt()
            }
        }
    }
}

/// Structured KiCad footprint/pad identity attached to a [`Pad`] when imported from a
/// component footprint (`None` on synthetic pads without footprint structure).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PadIdentity {
    /// Footprint reference designator (e.g., `"U1"`, `"R3"`).
    pub refdes: String,
    /// Pad number/pin identifier within the footprint (e.g., `"1"`, `"EP"`, `"0"`).
    pub number: String,
    /// `true` when the parent footprint is marked `dnp` or `board_only` in KiCad `(attr ...)`.
    pub dnp_or_board_only: bool,
}

/// Explicit KiCad pad fabrication property (`(property pad_prop_*)`).
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Hash)]
pub enum PadProperty {
    /// Standard pad with no special fabrication property.
    #[default]
    None,
    /// Explicit **Exposed Thermal Pad** / heatsink pad (`pad_prop_heatsink`).
    Heatsink,
    /// Ball-grid array pad (`pad_prop_bga`).
    Bga,
    /// Test-point pad (`pad_prop_testpoint`).
    TestPoint,
    /// Global or local fiducial pad (`pad_prop_fiducial_glob` / `pad_prop_fiducial_loc`).
    Fiducial,
    /// Castellated edge pad (`pad_prop_castellated`).
    Castellated,
    /// Mechanical pad (`pad_prop_mechanical`).
    Mechanical,
    /// Press-fit connector pad (`pad_prop_pressfit`).
    Pressfit,
}

/// Outer-side solder-mask aperture flags for a [`Pad`] (`F.Mask` / `B.Mask` / `*.Mask`).
///
/// Defaults to `{ front: true, back: true }` and is gated by outer copper layer presence
/// so synthetic SMD pads work out of the box without explicit mask configuration.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub struct PadMaskSides {
    /// `true` when the pad opens the front solder mask (`F.Mask`, `*.Mask`, or `F&B.Mask`).
    pub front: bool,
    /// `true` when the pad opens the back solder mask (`B.Mask`, `*.Mask`, or `F&B.Mask`).
    pub back: bool,
}

impl Default for PadMaskSides {
    fn default() -> Self {
        Self {
            front: true,
            back: true,
        }
    }
}

/// Granular board policy governing via-in-pad placement on same-net **Surface-Mount Pads (SMD)**.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Hash)]
pub enum ViaInPadPolicy {
    /// Disallow vias inside all same-net **Surface-Mount Pads (SMD)**, including **Exposed Thermal Pads**.
    Disallow,
    /// Permit vias inside **Exposed Thermal Pads** only; disallow in regular SMD pads (default).
    #[default]
    ThermalPadsOnly,
    /// Permit vias inside **Exposed Thermal Pads**, and inside regular SMD pads only when the via
    /// is IPC-4761 Type VII filled and capped (`filled && capped`).
    AllowFilledAndCapped,
    /// Permit vias inside all same-net SMD pads (`0` errors; `pcb-drc` emits `VP-001`
    /// `SolderWickingRisk` warnings for unprotected vias in regular SMD pads).
    AllowAll,
}

/// IPC-4761 / KiCad 10 via solder-mask tenting, filling, and capping protection properties.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub struct ViaProtection {
    /// `true` when the front solder mask tents (covers) the via annular ring and barrel.
    pub tented_front: bool,
    /// `true` when the back solder mask tents (covers) the via annular ring and barrel.
    pub tented_back: bool,
    /// `true` when the via barrel is resin/epoxy/copper filled (`(filling yes)`).
    pub filled: bool,
    /// `true` when the filled via is plated/capped flat (`(capping yes)`).
    pub capped: bool,
}

impl ViaProtection {
    /// Returns `true` when the via is IPC-4761 Type VII filled and capped (`filled && capped`).
    #[inline]
    pub const fn is_filled_and_capped(self) -> bool {
        self.filled && self.capped
    }
}

impl Default for ViaProtection {
    fn default() -> Self {
        // KiCad default when `(tenting ...)` / `(filling ...)` / `(capping ...)` are omitted.
        Self {
            tented_front: true,
            tented_back: true,
            filled: false,
            capped: false,
        }
    }
}

/// Drill hole geometry of a **Through-Hole Pad (THT)** or **Non-Plated Through-Hole (NPTH)**,
/// centered on `Pad::position` in pad-local unrotated coordinates.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum DrillShape {
    /// Circular drilled hole with diameter `Nm`.
    Circle(Nm),
    /// Slotted / oblong drilled hole inscribed in `width x height`, rotated by
    /// `Pad::rotation_mdeg`.
    Oval {
        /// Overall slot width along the pad-local X axis.
        width: Nm,
        /// Overall slot height along the pad-local Y axis.
        height: Nm,
    },
}

impl DrillShape {
    /// Returns `true` when every dimension of this drill shape is strictly positive.
    #[inline]
    pub const fn is_positive(self) -> bool {
        match self {
            Self::Circle(d) => d.0 > 0,
            Self::Oval { width, height } => width.0 > 0 && height.0 > 0,
        }
    }

    /// Returns `true` when this drill is a slotted oval (`DrillShape::Oval`).
    #[inline]
    pub const fn is_oval(self) -> bool {
        matches!(self, Self::Oval { .. })
    }

    /// Largest unrotated drill dimension (`d` for circles, `max(width, height)` for oval slots).
    #[inline]
    pub fn max_extent(self) -> Nm {
        match self {
            Self::Circle(d) => d,
            Self::Oval { width, height } => width.max(height),
        }
    }

    /// Smallest unrotated drill dimension (`d` for circles, `min(width, height)` for oval slots).
    #[inline]
    pub fn min_extent(self) -> Nm {
        match self {
            Self::Circle(d) => d,
            Self::Oval { width, height } => width.min(height),
        }
    }

    /// Outer bounding radius around `Pad::position` in nanometers.
    #[inline]
    pub fn bounding_radius_nm(self) -> f64 {
        self.max_extent().abs().half_f64()
    }

    /// Convert to the geometrically equivalent [`PadShape`] (`Circle` or `Oval`).
    #[inline]
    pub const fn as_pad_shape(self) -> PadShape {
        match self {
            Self::Circle(diameter) => PadShape::Circle { diameter },
            Self::Oval { width, height } => PadShape::Oval { width, height },
        }
    }

    /// Rotated axis-aligned bounding rectangle centered on `pos` for CCW `rotation_mdeg`.
    #[inline]
    pub fn rotated_bbox(self, pos: Point, rotation_mdeg: i32) -> Rect {
        self.as_pad_shape().rotated_bbox(pos, rotation_mdeg)
    }
}

impl std::fmt::Display for DrillShape {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match *self {
            Self::Circle(d) => write!(f, "{d}"),
            Self::Oval { width, height } => write!(f, "oval({width} x {height})"),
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
    /// Optional structured footprint/pad identity (`Some` on KiCad-imported pads; `None` on synthetic pads).
    pub identity: Option<PadIdentity>,
    /// Explicit KiCad pad fabrication property (defaults to [`PadProperty::None`]).
    pub property: PadProperty,
    /// Outer-side solder-mask aperture flags (defaults to `{ front: true, back: true }`).
    pub mask_layers: PadMaskSides,
    /// Drill/anchor center position of the pad in board coordinates.
    pub position: Point,
    /// Pad-local copper offset `(ox, oy)` in mathematical (+Y up) coordinates relative to
    /// `position` (rotated by `rotation_mdeg` even for [`PadShape::Circle`]).
    pub copper_offset: Point,
    /// Unrotated pad copper geometry (centered on [`Pad::copper_center`]).
    pub shape: PadShape,
    /// Pad orientation in millidegrees CCW in mathematical (+Y up) coordinates,
    /// normalized to `[0, 360_000)`.
    pub rotation_mdeg: i32,
    /// Copper layers on which this pad's copper is present.
    pub layers: LayerSet,
    /// Assigned electrical net (`None` for unconnected pads and **Non-Plated Through-Holes (NPTH)**).
    pub net: Option<NetId>,
    /// Optional drill hole geometry (`Some` for THT/NPTH pads, `None` for SMD pads).
    pub drill: Option<DrillShape>,
    /// Optional per-pad **Zone Outline** connection override (flattened from pad/footprint
    /// `(zone_connect ...)` in KiCad; `None` inherits the zone's `pad_connection`).
    pub zone_connect: Option<PadConnection>,
    /// Optional local **Edge-to-Edge Clearance** override (flattened from positive pad/footprint
    /// `(clearance ...)` in KiCad; `None` inherits netclass and zone clearance rules).
    pub clearance: Option<Nm>,
    /// Internal package bond-wire / pin-to-die propagation length (`(die_length ...)` in KiCad),
    /// added to **Effective Net Length** (defaults to `Nm::ZERO`).
    pub die_length: Nm,
    /// Preserved KiCad `(remove_unused_layers yes|no)` padstack flag for surgical round-trip export.
    pub remove_unused_layers: bool,
    /// Preserved KiCad `(keep_end_layers yes|no)` padstack flag for surgical round-trip export.
    pub keep_end_layers: bool,
}

#[inline]
fn rotate_local_vec(v: Point, rotation_mdeg: i32) -> Point {
    let ox = v.x.0;
    let oy = v.y.0;
    let (rx, ry) = match rotation_mdeg.rem_euclid(360_000) {
        0 => (ox, oy),
        90_000 => (-oy, ox),
        180_000 => (-ox, -oy),
        270_000 => (oy, -ox),
        rem => {
            let rad = (rem as f64) * std::f64::consts::PI / 180_000.0;
            let (sin, cos) = rad.sin_cos();
            let fx = ox as f64;
            let fy = oy as f64;
            (
                (fx * cos - fy * sin).round() as i64,
                (fx * sin + fy * cos).round() as i64,
            )
        }
    };
    Point::nm(rx, ry)
}

impl Pad {
    /// Returns `true` for surface-mount pads (pads without a plated drill hole).
    #[inline]
    pub fn is_smd(&self) -> bool {
        self.drill.is_none()
    }

    /// Returns `true` when this pad has a drill barrel and its copper shape does not extend
    /// beyond that barrel (`copper_offset == Point::ORIGIN` and shape dimensions `<=` drill).
    #[inline]
    pub fn copper_enclosed_by_drill(&self) -> bool {
        self.copper_offset == Point::ORIGIN
            && match (self.drill, &self.shape) {
                (Some(DrillShape::Circle(d)), PadShape::Circle { diameter }) => *diameter <= d,
                (
                    Some(DrillShape::Oval {
                        width: dw,
                        height: dh,
                    }),
                    PadShape::Oval {
                        width: sw,
                        height: sh,
                    },
                ) => *sw <= dw && *sh <= dh,
                _ => false,
            }
    }

    /// Returns `true` when this pad represents a **Non-Plated Through-Hole (NPTH)**
    /// (unconnected, zero copper offset, and pad shape enclosed by the drill barrel).
    #[inline]
    pub fn is_npth(&self) -> bool {
        self.net.is_none() && self.copper_enclosed_by_drill()
    }

    /// Returns `true` when this pad is a **Non-Plated Through-Hole (NPTH)** oval slot
    /// (`(pad ... np_thru_hole oval (drill oval a b))`), which KiCad enforces against
    /// `edge_clearance` as part of the board boundary.
    #[inline]
    pub fn is_npth_oval_slot(&self) -> bool {
        self.is_npth() && matches!(self.drill, Some(DrillShape::Oval { .. }))
    }

    /// World-space center of this pad's copper geometry: `position + rot(rotation_mdeg) * copper_offset`.
    ///
    /// Applies `rotation_mdeg` to `copper_offset` even for [`PadShape::Circle`].
    #[inline]
    pub fn copper_center(&self) -> Point {
        if self.copper_offset == Point::ORIGIN {
            return self.position;
        }
        let rotated = rotate_local_vec(self.copper_offset, self.rotation_mdeg);
        Point::nm(
            self.position.x.0 + rotated.x.0,
            self.position.y.0 + rotated.y.0,
        )
    }

    /// Transform a pad-local unrotated point (relative to [`Pad::copper_center`]) into world
    /// board coordinates by applying `self.rotation_mdeg` CCW and translating by
    /// `self.copper_center()`.
    #[inline]
    pub fn transform_local_point(&self, local: Point) -> Point {
        let center = self.copper_center();
        let rotated = rotate_local_vec(local, self.rotation_mdeg);
        Point::nm(center.x.0 + rotated.x.0, center.y.0 + rotated.y.0)
    }

    /// Transform [`PadShape::Polygons`] into world board coordinates, returning `None` for
    /// non-polygonal pad shapes.
    pub fn world_polygons(&self) -> Option<Vec<Polygon>> {
        let PadShape::Polygons(polys) = &self.shape else {
            return None;
        };
        let center = self.copper_center();
        let norm = self.rotation_mdeg.rem_euclid(360_000);
        let trig = match norm {
            0 | 90_000 | 180_000 | 270_000 => None,
            rem => {
                let rad = (rem as f64) * std::f64::consts::PI / 180_000.0;
                Some(rad.sin_cos())
            }
        };
        Some(
            polys
                .iter()
                .map(|poly| {
                    let vertices = poly
                        .vertices
                        .iter()
                        .map(|&v| {
                            let (rx, ry) = match (norm, trig) {
                                (0, _) => (v.x.0, v.y.0),
                                (90_000, _) => (-v.y.0, v.x.0),
                                (180_000, _) => (-v.x.0, -v.y.0),
                                (270_000, _) => (v.y.0, -v.x.0),
                                (_, Some((sin, cos))) => {
                                    let fx = v.x.0 as f64;
                                    let fy = v.y.0 as f64;
                                    (
                                        (fx * cos - fy * sin).round() as i64,
                                        (fx * sin + fy * cos).round() as i64,
                                    )
                                }
                                (_, None) => unreachable!(),
                            };
                            Point::nm(center.x.0 + rx, center.y.0 + ry)
                        })
                        .collect();
                    Polygon::new(vertices)
                })
                .collect(),
        )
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

    /// Axis-aligned bounding rectangle of the pad's copper geometry accounting for
    /// `copper_offset` and `rotation_mdeg`.
    #[inline]
    pub fn bbox(&self) -> Rect {
        self.shape
            .rotated_bbox(self.copper_center(), self.rotation_mdeg)
    }

    /// Axis-aligned bounding rectangle of the pad's drilled barrel (if any), centered on
    /// `position` and accounting for `rotation_mdeg`.
    #[inline]
    pub fn drill_bbox(&self) -> Option<Rect> {
        self.drill
            .map(|d| d.rotated_bbox(self.position, self.rotation_mdeg))
    }

    /// Axis-aligned bounding rectangle enclosing both the pad's copper geometry and its
    /// drilled barrel (when present).
    #[inline]
    pub fn total_bbox(&self) -> Rect {
        let bb = self.bbox();
        if let Some(dbb) = self.drill_bbox() {
            Rect {
                min: Point::new(bb.min.x.min(dbb.min.x), bb.min.y.min(dbb.min.y)),
                max: Point::new(bb.max.x.max(dbb.max.x), bb.max.y.max(dbb.max.y)),
            }
        } else {
            bb
        }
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

/// Geometric shape of a netless **Copper Graphic** primitive on a copper layer.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum CopperGraphicShape {
    /// Stroked copper line segment (from open `gr_line`/`fp_line`, tessellated arcs/curves,
    /// or perimeter edges of unfilled closed primitives).
    Segment {
        /// Segment start point in board coordinates.
        start: Point,
        /// Segment end point in board coordinates.
        end: Point,
        /// Stroke width (`>= 0 nm`; `0 nm` represents a hairline copper stroke).
        width: Nm,
    },
    /// Solid filled copper polygon (from filled `rect`/`circle`/`poly`, inflated outward
    /// by `stroke.width / 2` when `stroke.width > 0`).
    Polygon(Polygon),
}

/// Fixed, netless **Copper Graphic** primitive placed on a single copper layer.
///
/// Acts as a foreign copper obstacle for **Edge-to-Edge Clearance**,
/// **Hole-to-Copper Clearance**, and **Anti-Pads**, distinct from a [`Keepout`]
/// or **Filled Copper Zone** (ADR 0020).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CopperGraphic {
    /// Copper layer on which this **Copper Graphic** resides.
    pub layer: LayerId,
    /// Geometric primitive (`Segment` or `Polygon`).
    pub shape: CopperGraphicShape,
}

impl CopperGraphic {
    /// Construct a stroked line-segment **Copper Graphic** on `layer`.
    #[inline]
    pub const fn segment(layer: LayerId, start: Point, end: Point, width: Nm) -> Self {
        Self {
            layer,
            shape: CopperGraphicShape::Segment { start, end, width },
        }
    }

    /// Construct a solid filled polygon **Copper Graphic** on `layer`.
    #[inline]
    pub const fn polygon(layer: LayerId, polygon: Polygon) -> Self {
        Self {
            layer,
            shape: CopperGraphicShape::Polygon(polygon),
        }
    }

    /// Raw (uninflated) copper axis-aligned bounding box of this **Copper Graphic**.
    pub fn bbox(&self) -> Option<Rect> {
        match &self.shape {
            CopperGraphicShape::Segment { start, end, width } => {
                let half_w = Nm(width.0.max(0)).half_ceil();
                Some(Rect::new(*start, *end).expand(half_w))
            }
            CopperGraphicShape::Polygon(poly) => poly.bbox(),
        }
    }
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
    /// Optional per-zone minimum number of resolved **Thermal Relief** spokes
    /// (`None` inherits [`DesignRules::min_resolved_spokes`]; `Some(0)` disables the check).
    pub min_resolved_spokes: Option<u8>,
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
    /// `thermal_bridge_width = 0.5 mm`, [`IslandRemoval::Always`],
    /// `min_resolved_spokes = None`).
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
            min_resolved_spokes: None,
        }
    }

    /// Effective minimum number of resolved **Thermal Relief** spokes required for this zone
    /// (`self.min_resolved_spokes.or(rules.min_resolved_spokes).unwrap_or(0)`).
    #[inline]
    pub const fn effective_min_resolved_spokes(&self, rules: &DesignRules) -> u8 {
        match self.min_resolved_spokes {
            Some(v) => v,
            None => match rules.min_resolved_spokes {
                Some(v) => v,
                None => 0,
            },
        }
    }

    /// Resolve a pad's effective connection mode against this zone's default `pad_connection`
    /// (flattening [`PadConnection::ThruHoleOnly`] into [`PadConnection::Thermal`] for drilled
    /// pads and [`PadConnection::Solid`] for SMD pads).
    #[inline]
    pub const fn effective_pad_connection(&self, pad: &Pad) -> PadConnection {
        let mode = match pad.zone_connect {
            Some(m) => m,
            None => self.pad_connection,
        };
        match mode {
            PadConnection::Thermal => PadConnection::Thermal,
            PadConnection::Solid => PadConnection::Solid,
            PadConnection::ThruHoleOnly => {
                if pad.drill.is_some() {
                    PadConnection::Thermal
                } else {
                    PadConnection::Solid
                }
            }
            PadConnection::None => PadConnection::None,
        }
    }
}

/// Configured DRC severity for a resolved differential-pair, length, or skew constraint.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Hash)]
pub enum RuleSeverity {
    /// Emit as a hard DRC error (default).
    #[default]
    Error,
    /// Emit as an advisory DRC warning.
    Warning,
    /// Suppress violation emission (also used for KiCad `.kicad_dru` `exclusion`).
    Ignore,
}

/// Corner geometry style for **Meander** detours (from `.kicad_pro` `tuning_pattern_settings`).
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Hash)]
pub enum MeanderCornerStyle {
    /// 45° mitered/chamfered corners (`corner_style == 0` in KiCad).
    Chamfer,
    /// Arc-rounded corners (`corner_style != 0` in KiCad; default).
    #[default]
    Round,
}

/// Default geometry parameters for a single **Meander** tuning category.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct MeanderProfile {
    /// Minimum meander wave amplitude (KiCad default: `0.2 mm`).
    pub min_amplitude: Nm,
    /// Maximum meander wave amplitude (KiCad default: `1.0 mm`).
    pub max_amplitude: Nm,
    /// Center-to-center pitch between adjacent meander loops (KiCad default: `0.6 mm` single/skew, `1.0 mm` diff pair).
    pub spacing: Nm,
    /// Corner style (`Chamfer` or `Round`).
    pub corner_style: MeanderCornerStyle,
    /// Corner rounding radius percentage (`0..=100`, KiCad default: `80`).
    pub corner_radius_pct: u8,
    /// `false` = alternating symmetric meanders; `true` = one-sided meanders.
    pub single_sided: bool,
}

impl MeanderProfile {
    /// KiCad default profile for single-ended tracks and **Intra-Pair Skew** bumps.
    pub const DEFAULT_SINGLE: Self = Self {
        min_amplitude: Nm::from_um(200),
        max_amplitude: Nm::from_um(1_000),
        spacing: Nm::from_um(600),
        corner_style: MeanderCornerStyle::Round,
        corner_radius_pct: 80,
        single_sided: false,
    };

    /// KiCad default profile for coupled differential-pair length meanders (`spacing = 1.0 mm`).
    pub const DEFAULT_DIFF_PAIR: Self = Self {
        min_amplitude: Nm::from_um(200),
        max_amplitude: Nm::from_um(1_000),
        spacing: Nm::from_um(1_000),
        corner_style: MeanderCornerStyle::Round,
        corner_radius_pct: 80,
        single_sided: false,
    };
}

impl Default for MeanderProfile {
    fn default() -> Self {
        Self::DEFAULT_SINGLE
    }
}

/// Board-wide default **Meander** tuning profiles imported from `.kicad_pro` `tuning_pattern_settings`.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct TuningSettings {
    /// Defaults for single-ended track length tuning (`single_track_defaults`).
    pub single_track: MeanderProfile,
    /// Defaults for coupled **Differential Pair** length tuning (`diff_pair_defaults`).
    pub diff_pair: MeanderProfile,
    /// Defaults for **Intra-Pair Skew** phase-bump tuning (`diff_pair_skew_defaults`).
    pub diff_pair_skew: MeanderProfile,
}

impl Default for TuningSettings {
    fn default() -> Self {
        Self {
            single_track: MeanderProfile::DEFAULT_SINGLE,
            diff_pair: MeanderProfile::DEFAULT_DIFF_PAIR,
            diff_pair_skew: MeanderProfile::DEFAULT_SINGLE,
        }
    }
}

/// Layer-scoped **Coupled Gap** constraint for a [`DiffPair`] (from `.kicad_dru` `diff_pair_gap`
/// or `manifest.json` overrides).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DiffPairGapRule {
    /// Human-readable rule name (e.g., `.kicad_dru` rule name).
    pub name: String,
    /// Copper layers on which this constraint applies.
    pub layers: LayerSet,
    /// Optional minimum allowed **Coupled Gap**.
    pub min: Option<Nm>,
    /// Optional preferred **Coupled Gap** target.
    pub opt: Option<Nm>,
    /// Optional maximum allowed **Coupled Gap**.
    pub max: Option<Nm>,
    /// Configured DRC severity for violations of this rule.
    pub severity: RuleSeverity,
}

/// Layer-scoped **Uncoupled Length** constraint for a [`DiffPair`] (from `.kicad_dru`
/// `diff_pair_uncoupled` or `manifest.json` overrides).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DiffPairUncoupledRule {
    /// Human-readable rule name (e.g., `.kicad_dru` rule name).
    pub name: String,
    /// Copper layers on which this constraint applies.
    pub layers: LayerSet,
    /// Maximum allowed **Uncoupled Length** across `layers`.
    pub max: Nm,
    /// Configured DRC severity for violations of this rule.
    pub severity: RuleSeverity,
}

/// Resolved **Differential Pair** definition on a [`crate::Board`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DiffPair {
    /// Unique pair identifier on the board.
    pub id: DiffPairId,
    /// Human-readable pair stem/name (e.g., `"/USB_D"` or `"USB_CONN"`).
    pub name: String,
    /// Positive (`+` / `P`) electrical net.
    pub pos: NetId,
    /// Negative (`-` / `N`) electrical net.
    pub neg: NetId,
    /// Preferred **Routing Target** trace width for both coupled legs.
    pub trace_width: Nm,
    /// Preferred **Routing Target** **Coupled Gap** between the positive and negative legs.
    pub coupled_gap: Nm,
    /// Preferred **Routing Target** edge-to-edge gap between **Matched Via Pair** copper rings.
    pub via_gap: Nm,
    /// Optional downward-only implicit intra-pair clearance reduction (e.g., when `.kicad_pro`
    /// `diff_pair_gap < clearance`), never raising clearance above standard netclass spacing.
    pub intra_pair_clearance: Option<Nm>,
    /// Layer-scoped hard **Coupled Gap** constraints.
    pub gap_rules: Vec<DiffPairGapRule>,
    /// Layer-scoped hard **Uncoupled Length** constraints.
    pub uncoupled_rules: Vec<DiffPairUncoupledRule>,
}

impl DiffPair {
    /// Returns `true` if `net` is either the positive or negative leg of this pair.
    #[inline]
    pub const fn contains_net(&self, net: NetId) -> bool {
        self.pos.0 == net.0 || self.neg.0 == net.0
    }

    /// Returns the complementary leg for `net`, or `None` if `net` is not in this pair.
    #[inline]
    pub const fn mate(&self, net: NetId) -> Option<NetId> {
        if self.pos.0 == net.0 {
            Some(self.neg)
        } else if self.neg.0 == net.0 {
            Some(self.pos)
        } else {
            None
        }
    }

    /// Returns `true` if `a` and `b` are the complementary positive and negative legs of this pair.
    #[inline]
    pub const fn is_pair(&self, a: NetId, b: NetId) -> bool {
        (self.pos.0 == a.0 && self.neg.0 == b.0) || (self.pos.0 == b.0 && self.neg.0 == a.0)
    }

    /// Returns the layer-agnostic downward-only intra-pair clearance candidate, considering both
    /// `intra_pair_clearance` and any active (non-ignored) `LayerSet::All` `gap_rules` `min` bounds.
    pub fn intra_pair_clearance_all_layers(&self) -> Option<Nm> {
        let mut best = self.intra_pair_clearance;
        for rule in &self.gap_rules {
            if rule.severity == RuleSeverity::Ignore || rule.layers != LayerSet::All {
                continue;
            }
            if let Some(min_gap) = rule.min {
                best = Some(best.map_or(min_gap, |cur| cur.min(min_gap)));
            }
        }
        best
    }

    /// Returns the downward-only intra-pair clearance candidate on `layer`, considering both
    /// `intra_pair_clearance` and any active (non-ignored) `gap_rules` with a `min` bound on `layer`.
    pub fn intra_pair_clearance_on_layer(&self, layer: LayerId) -> Option<Nm> {
        let mut best = self.intra_pair_clearance;
        for rule in &self.gap_rules {
            if rule.severity == RuleSeverity::Ignore || !rule.layers.contains(layer) {
                continue;
            }
            if let Some(min_gap) = rule.min {
                best = Some(best.map_or(min_gap, |cur| cur.min(min_gap)));
            }
        }
        best
    }
}

/// Resolved **Effective Net Length** constraint on one or more nets.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct LengthRule {
    /// Human-readable rule name.
    pub name: String,
    /// Electrical nets governed by this length rule.
    pub nets: Vec<NetId>,
    /// Copper layers included when measuring **Effective Net Length**.
    pub layers: LayerSet,
    /// Optional minimum **Effective Net Length**.
    pub min: Option<Nm>,
    /// Optional target **Effective Net Length**.
    pub opt: Option<Nm>,
    /// Optional maximum **Effective Net Length**.
    pub max: Option<Nm>,
    /// Configured DRC severity for violations of this rule.
    pub severity: RuleSeverity,
}

/// Target scope of a [`SkewRule`]: either **Intra-Pair Skew** on a single [`DiffPair`] or
/// **Group Skew** across a **Length-Match Group** of `>= 2` distinct nets.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum SkewScope {
    /// **Intra-Pair Skew** between the positive and negative legs of a single [`DiffPair`].
    IntraPair(DiffPairId),
    /// **Group Skew** across a **Length-Match Group** of `>= 2` distinct nets.
    Group(Vec<NetId>),
}

/// Resolved **Intra-Pair Skew** or **Group Skew** constraint.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SkewRule {
    /// Human-readable rule name.
    pub name: String,
    /// Pair or net-group scope of this skew constraint.
    pub scope: SkewScope,
    /// Copper layers included when measuring **Effective Net Length**.
    pub layers: LayerSet,
    /// Optional minimum non-negative skew magnitude (for non-reference nets).
    pub min: Option<Nm>,
    /// Optional target skew magnitude.
    pub opt: Option<Nm>,
    /// Optional maximum allowed skew magnitude.
    pub max: Option<Nm>,
    /// Configured DRC severity for violations of this rule.
    pub severity: RuleSeverity,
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
    /// Hard **DRC Floor** minimum **Hole-to-Copper Clearance** from drilled barrels
    /// to foreign copper (`None` falls back to `0 nm`).
    pub min_hole_clearance: Option<Nm>,
    /// Hard **DRC Floor** minimum **Hole-to-Hole Clearance** between overlapping-span
    /// drilled barrels (`None` falls back to `0 nm`).
    pub min_hole_to_hole: Option<Nm>,
    /// Granular policy governing vias overlapping same-net **Surface-Mount Pads (SMD)**
    /// (defaults to [`ViaInPadPolicy::ThermalPadsOnly`]).
    pub via_in_pad: ViaInPadPolicy,
    /// Board-wide default via tenting/filling/capping protection (`VP-001`),
    /// inherited by any [`crate::Via`] with `protection: None`.
    pub via_protection: ViaProtection,
    /// When `false` (default), every via must be a **Through-Via** spanning from
    /// the outermost top copper layer to the outermost bottom copper layer;
    /// **Blind/Buried Vias** are disallowed.
    pub allow_blind_buried_vias: bool,
    /// When `false` (default), **Microvias** (`ViaKind::Micro`) are disallowed by DRC.
    pub allow_microvias: bool,
    /// Hard **DRC Floor** minimum **Microvia** outer diameter (`None` falls back to
    /// [`Self::effective_min_via_diameter`]).
    pub min_microvia_diameter: Option<Nm>,
    /// Hard **DRC Floor** minimum **Microvia** drill diameter (`None` falls back to
    /// [`Self::effective_min_via_drill`]).
    pub min_microvia_drill: Option<Nm>,
    /// Optional board-wide minimum number of resolved **Thermal Relief** spokes per pad
    /// (`None` or `Some(0)` disables starved-thermal checking; KiCad `.kicad_pro` typically loads `Some(2)`).
    pub min_resolved_spokes: Option<u8>,
    /// Whether **Via Transition Height** is added to **Effective Net Length** calculations
    /// (KiCad `use_height_for_length_calcs`, default `true`).
    pub use_height_for_length_calcs: bool,
    /// Board-wide default **Meander** tuning profiles (`tuning_pattern_settings`).
    pub tuning_settings: TuningSettings,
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

    /// Effective **DRC Floor** minimum **Hole-to-Copper Clearance**
    /// (`min_hole_clearance.unwrap_or(Nm::ZERO)`).
    #[inline]
    pub const fn effective_min_hole_clearance(&self) -> Nm {
        match self.min_hole_clearance {
            Some(v) => v,
            None => Nm::ZERO,
        }
    }

    /// Effective **DRC Floor** minimum **Hole-to-Hole Clearance**
    /// (`min_hole_to_hole.unwrap_or(Nm::ZERO)`).
    #[inline]
    pub const fn effective_min_hole_to_hole(&self) -> Nm {
        match self.min_hole_to_hole {
            Some(v) => v,
            None => Nm::ZERO,
        }
    }

    /// Effective **DRC Floor** minimum **Microvia** outer diameter
    /// (`min_microvia_diameter.unwrap_or_else(|| self.effective_min_via_diameter())`).
    #[inline]
    pub const fn effective_min_microvia_diameter(&self) -> Nm {
        match self.min_microvia_diameter {
            Some(v) => v,
            None => self.effective_min_via_diameter(),
        }
    }

    /// Effective **DRC Floor** minimum **Microvia** drill diameter
    /// (`min_microvia_drill.unwrap_or_else(|| self.effective_min_via_drill())`).
    #[inline]
    pub const fn effective_min_microvia_drill(&self) -> Nm {
        match self.min_microvia_drill {
            Some(v) => v,
            None => self.effective_min_via_drill(),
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
            min_hole_clearance: None,
            min_hole_to_hole: None,
            via_in_pad: ViaInPadPolicy::default(),
            via_protection: ViaProtection::default(),
            allow_blind_buried_vias: false,
            allow_microvias: false,
            min_microvia_diameter: None,
            min_microvia_drill: None,
            min_resolved_spokes: None,
            use_height_for_length_calcs: true,
            tuning_settings: TuningSettings::default(),
        }
    }
}
