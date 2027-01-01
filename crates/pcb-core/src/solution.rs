use crate::board::{LayerSet, ViaProtection};
use crate::geom::{Point, Polygon, Rect, Segment};
use crate::ids::{LayerId, NetId};
use crate::units::Nm;

/// A single copper trace segment with round end-caps (capsule geometry).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Track {
    /// Electrical net this track belongs to.
    pub net: NetId,
    /// Copper layer carrying this track.
    pub layer: LayerId,
    /// Centerline start point.
    pub start: Point,
    /// Centerline end point.
    pub end: Point,
    /// Copper width of the track.
    pub width: Nm,
}

impl Track {
    /// Return this track's centerline as a `Segment`.
    #[inline]
    pub const fn segment(&self) -> Segment {
        Segment::new(self.start, self.end)
    }

    /// Centerline length of this track in nanometers.
    #[inline]
    pub fn length_nm(&self) -> f64 {
        self.start.distance_nm(self.end)
    }
}

/// Classification of a plated via (**Standard** through/blind/buried vs. laser-drilled **Microvia**).
///
/// Through vs. blind/buried classification for [`ViaKind::Standard`] remains derived from
/// `start_layer..=end_layer` via [`Via::is_through`].
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Hash)]
pub enum ViaKind {
    /// Standard mechanically drilled **Through-Via** or **Blind/Buried Via** (default).
    #[default]
    Standard,
    /// Laser-drilled **Microvia** connecting two adjacent copper layers, governed by
    /// dedicated microvia **DRC Floors**.
    Micro,
}

/// A plated via connecting copper layers `start_layer..=end_layer`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Via {
    /// Electrical net this via belongs to.
    pub net: NetId,
    /// Center position of the via barrel.
    pub position: Point,
    /// Outer copper pad diameter of the via.
    pub diameter: Nm,
    /// Plated drill hole diameter of the via.
    pub drill: Nm,
    /// One endpoint of this via's **Via Span**.
    pub start_layer: LayerId,
    /// Opposite endpoint of this via's **Via Span**.
    pub end_layer: LayerId,
    /// Optional per-via tenting/filling/capping override (`None` inherits [`crate::DesignRules::via_protection`]).
    pub protection: Option<ViaProtection>,
    /// Via classification ([`ViaKind::Standard`] or [`ViaKind::Micro`]).
    pub kind: ViaKind,
    /// Optional explicit set of copper layers on which this via's annular ring is flashed.
    ///
    /// When `None` (default), every layer in `start_layer..=end_layer` is flashed.
    /// When `Some(set)` (populated on import when KiCad `(remove_unused_layers yes)` is set),
    /// spanned layers absent from `set` have their annular ring stripped and are measured from
    /// `drill / 2` in DRC and copper pours.
    pub flashed_layers: Option<LayerSet>,
    /// Preserved KiCad `(remove_unused_layers yes|no)` padstack flag for surgical round-trip export.
    pub remove_unused_layers: bool,
    /// Preserved KiCad `(keep_end_layers yes|no)` padstack flag for surgical round-trip export.
    pub keep_end_layers: bool,
}

impl Via {
    /// Construct a standard all-spanned-layers-flashed [`Via`] with `protection = None`,
    /// `remove_unused_layers = false`, and `keep_end_layers = false`.
    #[inline]
    pub const fn standard(
        net: NetId,
        position: Point,
        diameter: Nm,
        drill: Nm,
        start_layer: LayerId,
        end_layer: LayerId,
    ) -> Self {
        Self {
            net,
            position,
            diameter,
            drill,
            start_layer,
            end_layer,
            protection: None,
            kind: ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        }
    }

    /// Resolve this via's effective [`ViaProtection`], falling back to `board_default` when `protection` is `None`.
    #[inline]
    pub const fn effective_protection(&self, board_default: ViaProtection) -> ViaProtection {
        match self.protection {
            Some(p) => p,
            None => board_default,
        }
    }

    /// Returns `true` if this via's **Via Span** includes `layer`.
    #[inline]
    pub fn spans_layer(&self, layer: LayerId) -> bool {
        let lo = self.start_layer.min(self.end_layer);
        let hi = self.start_layer.max(self.end_layer);
        layer >= lo && layer <= hi
    }

    /// Returns `true` if this via has a flashed annular copper ring on `layer`.
    ///
    /// Always `false` for layers outside `start_layer..=end_layer`. When `flashed_layers` is
    /// `None`, every spanned layer is flashed; when `Some(set)`, only layers in `set` are flashed.
    #[inline]
    pub fn is_flashed_on(&self, layer: LayerId) -> bool {
        if !self.spans_layer(layer) {
            return false;
        }
        match &self.flashed_layers {
            None => true,
            Some(set) => set.contains(layer),
        }
    }

    /// Effective outer copper diameter of this via on `layer`: `self.diameter` when flashed
    /// on `layer`, or `self.drill` when unflashed (barrel-only).
    #[inline]
    pub fn copper_diameter_on(&self, layer: LayerId) -> Nm {
        if self.is_flashed_on(layer) {
            self.diameter
        } else {
            self.drill
        }
    }

    /// Returns `true` if this via's **Via Span** shares at least one copper layer with `other`.
    #[inline]
    pub fn spans_overlap(&self, other: &Via) -> bool {
        let self_lo = self.start_layer.min(self.end_layer);
        let self_hi = self.start_layer.max(self.end_layer);
        let other_lo = other.start_layer.min(other.end_layer);
        let other_hi = other.start_layer.max(other.end_layer);
        self_lo <= other_hi && other_lo <= self_hi
    }

    /// Returns `true` if this via is a **Through-Via** spanning from `top` to `bottom`
    /// (normalizing reversed `start_layer > end_layer` spans).
    #[inline]
    pub fn is_through(&self, top: LayerId, bottom: LayerId) -> bool {
        let lo = self.start_layer.min(self.end_layer);
        let hi = self.start_layer.max(self.end_layer);
        (lo, hi) == (top, bottom)
    }
}

/// Classification of a [`FilledZone`] governing which **Keepout** restrictions apply.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Hash)]
pub enum FilledZoneKind {
    /// Poured copper plane/island governed by `KeepoutRestrictions::copper_pours`.
    #[default]
    Pour,
    /// Tapered pad/via **Teardrop** governed by `KeepoutRestrictions::tracks`.
    Teardrop,
}

/// A single contiguous **Filled Copper Zone** island with an outer boundary ring and
/// zero or more interior hole rings (`outer \ union(holes)`).
///
/// In-repo pours emit CCW `outer` rings and CW `holes` rings without synthetic
/// **Keyhole Seams**, while KiCad-imported reference polygons load into `outer`
/// with empty `holes` (preserving **Keyhole Seam** compatibility). Winding is a
/// pourer convention rather than an enforced validation invariant.
#[derive(Clone, Debug, Default, PartialEq, Eq, Hash)]
pub struct FilledPolygon {
    /// Outer boundary ring of the copper island.
    pub outer: Polygon,
    /// Interior cutout rings (voids / **Anti-Pads** / clearance cutouts) inside `outer`.
    pub holes: Vec<Polygon>,
}

impl FilledPolygon {
    /// Construct a hole-aware filled polygon from an outer ring and interior hole rings.
    pub fn new(outer: Polygon, holes: Vec<Polygon>) -> Self {
        Self { outer, holes }
    }

    /// Construct a filled polygon with no interior holes (e.g., solid islands or legacy
    /// KiCad **Keyhole Seam** polygons).
    pub fn solid(outer: Polygon) -> Self {
        Self {
            outer,
            holes: Vec::new(),
        }
    }

    /// Returns `true` when the outer boundary ring has at least 3 vertices.
    #[inline]
    pub fn is_valid(&self) -> bool {
        self.outer.is_valid()
    }

    /// Axis-aligned bounding rectangle of the outer boundary ring, or `None` if empty.
    #[inline]
    pub fn bbox(&self) -> Option<Rect> {
        self.outer.bbox()
    }

    /// Test whether `p` lies inside or on the boundary of `outer \ union(holes)`.
    ///
    /// Points strictly inside any interior hole return `false`, while points on the
    /// outer boundary or on a hole boundary return `true`. Retains **Keyhole Seam**
    /// compatibility when `holes` is empty.
    pub fn contains_point(&self, p: Point) -> bool {
        if !self.outer.contains_point(p) {
            return false;
        }
        for hole in &self.holes {
            if hole.contains_point_strictly(p) {
                return false;
            }
        }
        true
    }

    /// Net unsigned copper area of `outer \ union(holes)` in `nm²` using exact `i128` shoelace math.
    pub fn area_nm2(&self) -> u128 {
        let outer_twice = self.outer.twice_signed_area_i128().unsigned_abs();
        let holes_twice: u128 = self
            .holes
            .iter()
            .map(|h| h.twice_signed_area_i128().unsigned_abs())
            .fold(0u128, u128::saturating_add);
        outer_twice.saturating_sub(holes_twice) / 2
    }
}

/// A filled copper pour / plane island belonging to a net on a copper layer.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub struct FilledZone {
    /// Electrical net this **Filled Copper Zone** belongs to.
    pub net: NetId,
    /// Copper layer carrying this **Filled Copper Zone**.
    pub layer: LayerId,
    /// Classification distinguishing poured copper planes from **Teardrops**.
    pub kind: FilledZoneKind,
    /// Optional per-zone minimum clearance override (e.g. from KiCad `(connect_pads (clearance c))`).
    /// When `None`, standard board/net effective clearance rules apply.
    pub clearance: Option<Nm>,
    /// Hole-aware filled copper polygons (each represents one contiguous copper island).
    pub polygons: Vec<FilledPolygon>,
}

/// Pure routed copper output produced by a `Router` (or imported from a routed board).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct RoutingSolution {
    /// Routed copper track segments.
    pub tracks: Vec<Track>,
    /// Routed plated vias.
    pub vias: Vec<Via>,
    /// Optional filled copper pours / planes (e.g. GND or power fills from KiCad).
    pub zones: Vec<FilledZone>,
}

impl RoutingSolution {
    /// Create an empty routing solution with no tracks, vias, or zones.
    pub fn new() -> Self {
        Self::default()
    }
}

/// Engine-agnostic debug primitives so any router style (grid congestion,
/// CDT triangulation, visibility graph, etc.) can emit visual overlays for SVG.
#[derive(Clone, Debug, PartialEq)]
pub enum DebugPrimitive {
    /// Stroked line segment overlay.
    Line {
        /// Line start point.
        start: Point,
        /// Line end point.
        end: Point,
        /// CSS stroke color string.
        color: String,
        /// Stroke width.
        width: Nm,
        /// Opacity in `0.0..=1.0`.
        opacity: f32,
    },
    /// Filled axis-aligned rectangle overlay.
    Rect {
        /// Rectangle bounds.
        rect: Rect,
        /// CSS fill color string.
        fill: String,
        /// Opacity in `0.0..=1.0`.
        opacity: f32,
    },
    /// Stroked/filled circle overlay.
    Circle {
        /// Circle center point.
        center: Point,
        /// Circle radius.
        radius: Nm,
        /// CSS color string.
        color: String,
        /// Opacity in `0.0..=1.0`.
        opacity: f32,
    },
    /// Text annotation anchored at a board coordinate.
    Label {
        /// Anchor point for the label.
        position: Point,
        /// Text content to display.
        text: String,
        /// CSS text color string.
        color: String,
    },
    /// Filled and/or stroked hole-aware polygon overlay (e.g., pruned **Dead Copper** outlines).
    Polygon {
        /// Outer boundary ring of the polygon.
        outer: Polygon,
        /// Interior hole rings cut out via even-odd fill.
        holes: Vec<Polygon>,
        /// CSS fill color string (use `"none"` for outline-only polygons).
        fill: String,
        /// Optional CSS stroke color string.
        stroke: Option<String>,
        /// Render the stroke with a dashed pattern when `true`.
        dashed: bool,
        /// Opacity in `0.0..=1.0`.
        opacity: f32,
    },
}

/// A named group of debug primitives (rendered as a separate `<g>` layer in SVG).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DebugLayer {
    /// Human-readable layer name used as the SVG group identifier.
    pub name: String,
    /// Ordered debug primitives belonging to this overlay layer.
    pub primitives: Vec<DebugPrimitive>,
}

impl DebugLayer {
    /// Create an empty debug overlay layer with the given `name`.
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            primitives: Vec::new(),
        }
    }
}

/// Collection of optional debug layers emitted by a router.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DebugOverlay {
    /// Non-empty debug overlay layers in draw order.
    pub layers: Vec<DebugLayer>,
}

impl DebugOverlay {
    /// Create an empty debug overlay collection.
    pub fn new() -> Self {
        Self::default()
    }

    /// Returns `true` if no debug layer contains any primitives.
    pub fn is_empty(&self) -> bool {
        self.layers.iter().all(|l| l.primitives.is_empty())
    }

    /// Append `layer` to this overlay if it contains at least one primitive.
    pub fn push_layer(&mut self, layer: DebugLayer) {
        if !layer.primitives.is_empty() {
            self.layers.push(layer);
        }
    }
}

/// Wall-clock duration of a single named routing phase.
#[derive(Clone, Debug, PartialEq)]
pub struct PhaseTiming {
    /// Structured phase identifier (e.g., `"shape.pathfinder"` or `"pour.stage2_initial_fill"`).
    pub name: String,
    /// Wall-clock duration spent in this phase, in milliseconds.
    pub elapsed_ms: f64,
}

/// Execution telemetry returned alongside a routing solution.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct RouteStats {
    /// Wall-clock routing duration in milliseconds.
    pub elapsed_ms: f64,
    /// Number of solver iterations performed (e.g., PathFinder rip-up passes).
    pub iterations: u32,
    /// Optional estimated heap memory footprint of the router's working buffers, in bytes.
    pub estimated_heap_bytes: Option<u64>,
    /// Free-form diagnostic notes emitted by the router.
    pub notes: Vec<String>,
    /// Structured per-phase wall-clock timing breakdown emitted by routers and pour wrappers.
    pub phases: Vec<PhaseTiming>,
}

/// Complete output from invoking `Router::route`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct RouteOutput {
    /// Routed copper geometry (tracks, vias, and optional zones).
    pub solution: RoutingSolution,
    /// Solver timing, iteration, and memory telemetry.
    pub stats: RouteStats,
    /// Optional engine-specific visual debug overlays.
    pub debug: DebugOverlay,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn track_segment_matches_endpoints() {
        let t = Track {
            net: NetId(1),
            layer: LayerId::TOP,
            start: Point::mm(1.0, 2.0),
            end: Point::mm(4.0, 6.0),
            width: Nm::from_mm(0.25),
        };
        assert_eq!(
            t.segment(),
            Segment::new(Point::mm(1.0, 2.0), Point::mm(4.0, 6.0))
        );
        assert!((t.segment().length_nm() - t.length_nm()).abs() < 1e-9);
    }

    #[test]
    fn via_spans_overlap_checks_inclusive_layer_ranges() {
        let make_via = |start: u8, end: u8| {
            Via::standard(
                NetId(1),
                Point::mm(5.0, 5.0),
                Nm::from_um(600),
                Nm::from_um(300),
                LayerId(start),
                LayerId(end),
            )
        };

        // Disjoint blind/buried spans: L0..=L1 and L2..=L3
        let top_blind = make_via(0, 1);
        let bot_blind = make_via(2, 3);
        assert!(!top_blind.spans_overlap(&bot_blind));
        assert!(!bot_blind.spans_overlap(&top_blind));

        // Boundary-sharing spans: L0..=L1 and L1..=L2
        let mid_buried = make_via(1, 2);
        assert!(top_blind.spans_overlap(&mid_buried));
        assert!(mid_buried.spans_overlap(&top_blind));
        assert!(mid_buried.spans_overlap(&bot_blind));
        assert!(bot_blind.spans_overlap(&mid_buried));

        // Reversed start_layer > end_layer still normalizes properly
        let rev_top = make_via(1, 0);
        let rev_bot = make_via(3, 2);
        assert!(!rev_top.spans_overlap(&rev_bot));
        assert!(rev_top.spans_overlap(&make_via(2, 1)));

        // Through-via overlaps every sub-span
        let through = make_via(0, 3);
        assert!(through.spans_overlap(&top_blind));
        assert!(through.spans_overlap(&mid_buried));
        assert!(through.spans_overlap(&bot_blind));
        assert!(through.spans_overlap(&through));
    }

    #[test]
    fn route_stats_default_has_no_estimated_heap_bytes() {
        let stats = RouteStats::default();
        assert_eq!(stats.elapsed_ms, 0.0);
        assert_eq!(stats.iterations, 0);
        assert_eq!(stats.estimated_heap_bytes, None);
        assert!(stats.notes.is_empty());
        assert!(stats.phases.is_empty());
    }

    #[test]
    fn via_is_through_checks_full_stackup_and_reversed_spans() {
        let make_via = |start: u8, end: u8| {
            Via::standard(
                NetId(1),
                Point::mm(5.0, 5.0),
                Nm::from_um(600),
                Nm::from_um(300),
                LayerId(start),
                LayerId(end),
            )
        };

        // 1-layer board (top == bottom == L0)
        assert!(make_via(0, 0).is_through(LayerId(0), LayerId(0)));
        assert!(!make_via(0, 1).is_through(LayerId(0), LayerId(0)));

        // 2-layer board (L0..=L1)
        assert!(make_via(0, 1).is_through(LayerId(0), LayerId(1)));
        assert!(make_via(1, 0).is_through(LayerId(0), LayerId(1)));
        assert!(!make_via(0, 0).is_through(LayerId(0), LayerId(1)));
        assert!(!make_via(1, 1).is_through(LayerId(0), LayerId(1)));

        // 4-layer board (L0..=L3)
        assert!(make_via(0, 3).is_through(LayerId(0), LayerId(3)));
        assert!(make_via(3, 0).is_through(LayerId(0), LayerId(3)));
        assert!(!make_via(0, 1).is_through(LayerId(0), LayerId(3)));
        assert!(!make_via(1, 0).is_through(LayerId(0), LayerId(3)));
        assert!(!make_via(1, 2).is_through(LayerId(0), LayerId(3)));
        assert!(!make_via(2, 1).is_through(LayerId(0), LayerId(3)));
        assert!(!make_via(2, 3).is_through(LayerId(0), LayerId(3)));
        assert!(!make_via(3, 2).is_through(LayerId(0), LayerId(3)));
        assert!(!make_via(1, 1).is_through(LayerId(0), LayerId(3)));
    }

    #[test]
    fn via_spans_layer_and_debug_overlay() {
        let buried = Via::standard(
            NetId(1),
            Point::mm(1.0, 1.0),
            Nm::from_um(600),
            Nm::from_um(300),
            LayerId(2),
            LayerId(1),
        );
        assert!(!buried.spans_layer(LayerId(0)));
        assert!(buried.spans_layer(LayerId(1)));
        assert!(buried.spans_layer(LayerId(2)));
        assert!(!buried.spans_layer(LayerId(3)));

        let mut overlay = DebugOverlay::new();
        assert!(overlay.is_empty());

        // Empty layer must not be pushed.
        overlay.push_layer(DebugLayer::new("empty"));
        assert!(overlay.layers.is_empty());
        assert!(overlay.is_empty());

        let mut layer = DebugLayer::new("congestion");
        layer.primitives.push(DebugPrimitive::Circle {
            center: Point::nm(0, 0),
            radius: Nm(100),
            color: "#fff".to_string(),
            opacity: 0.5,
        });
        overlay.push_layer(layer);
        assert_eq!(overlay.layers.len(), 1);
        assert!(!overlay.is_empty());
    }

    #[test]
    fn filled_polygon_and_debug_polygon_preserve_outer_and_holes() {
        let outer = Polygon::from_rect(Rect::from_mm(0.0, 0.0, 10.0, 10.0));
        let hole = Polygon::from_rect(Rect::from_mm(3.0, 3.0, 7.0, 7.0));

        let solid = FilledPolygon::solid(outer.clone());
        assert!(solid.is_valid());
        assert!(solid.holes.is_empty());
        assert_eq!(solid.bbox(), Some(Rect::from_mm(0.0, 0.0, 10.0, 10.0)));

        let perforated = FilledPolygon::new(outer.clone(), vec![hole.clone()]);
        assert!(perforated.is_valid());
        assert_eq!(perforated.holes.len(), 1);
        assert_eq!(perforated.bbox(), solid.bbox());

        let prim = DebugPrimitive::Polygon {
            outer,
            holes: vec![hole],
            fill: "none".to_string(),
            stroke: Some("#f59e0b".to_string()),
            dashed: true,
            opacity: 0.75,
        };
        let mut layer = DebugLayer::new("dead-copper");
        layer.primitives.push(prim);
        let mut overlay = DebugOverlay::new();
        overlay.push_layer(layer);
        assert_eq!(overlay.layers.len(), 1);
    }

    #[test]
    fn via_is_flashed_on_and_copper_diameter_on_respect_flashed_layers() {
        let mut via = Via::standard(
            NetId(1),
            Point::mm(5.0, 5.0),
            Nm::from_um(1000),
            Nm::from_um(300),
            LayerId(0),
            LayerId(3),
        );
        // Default: all spanned layers flashed.
        for l in 0..=3 {
            assert!(via.is_flashed_on(LayerId(l)));
            assert_eq!(via.copper_diameter_on(LayerId(l)), Nm::from_um(1000));
        }
        assert!(!via.is_flashed_on(LayerId(4)));

        // Explicit flashed subset: only outer layers F.Cu (0) and B.Cu (3) flashed.
        via.flashed_layers = Some(LayerSet::Some(vec![LayerId(0), LayerId(3)]));
        via.remove_unused_layers = true;
        via.keep_end_layers = true;
        assert!(via.is_flashed_on(LayerId(0)));
        assert!(!via.is_flashed_on(LayerId(1)));
        assert!(!via.is_flashed_on(LayerId(2)));
        assert!(via.is_flashed_on(LayerId(3)));
        assert_eq!(via.copper_diameter_on(LayerId(0)), Nm::from_um(1000));
        assert_eq!(via.copper_diameter_on(LayerId(1)), Nm::from_um(300));
        assert_eq!(via.copper_diameter_on(LayerId(2)), Nm::from_um(300));
        assert_eq!(via.copper_diameter_on(LayerId(3)), Nm::from_um(1000));
    }
}
