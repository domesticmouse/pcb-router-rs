use std::cmp::Ordering;
use std::collections::HashSet;
use std::fmt;

use super::{
    Board, CopperGraphicShape, DiffPairGapRule, DrillShape, LayerSet, Pad, PadShape, SkewScope,
};
use crate::geom::{Point, Polygon};
use crate::ids::{DiffPairId, LayerId, NetId, PadId};
use crate::units::Nm;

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
    /// Pad drill dimensions are non-positive.
    InvalidPadDrill {
        /// Name of the offending pad.
        pad: String,
        /// Invalid drill shape.
        drill: DrillShape,
    },
    /// Pad rotation in millidegrees lies outside `[0, 360_000)`.
    InvalidPadRotation {
        /// Name of the offending pad.
        pad: String,
        /// Out-of-range rotation in millidegrees.
        rotation_mdeg: i32,
    },
    /// Pad local **Edge-to-Edge Clearance** override is negative.
    InvalidPadClearance {
        /// Name of the offending pad.
        pad: String,
        /// Invalid negative clearance.
        clearance: Nm,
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

    /// **Copper Graphic** references a [`LayerId`] not present in `Board::layers`.
    UnknownCopperGraphicLayer {
        /// Zero-based index of the graphic in `Board::copper_graphics`.
        index: usize,
        /// Unknown layer identifier.
        layer: LayerId,
    },
    /// **Copper Graphic** segment has a negative stroke width.
    InvalidCopperGraphicWidth {
        /// Zero-based index of the graphic in `Board::copper_graphics`.
        index: usize,
        /// Invalid negative stroke width.
        width: Nm,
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

    /// Layer copper thickness is non-positive.
    InvalidLayerThickness {
        /// Offending layer identifier.
        layer: LayerId,
        /// Invalid thickness value.
        thickness: Nm,
    },
    /// `Board::stackup_dielectrics` length does not match `0` or `layers.len().saturating_sub(1)`.
    InvalidStackupDielectricsLength {
        /// Observed dielectric entry count.
        found: usize,
        /// Expected non-empty dielectric entry count (`layers.len().saturating_sub(1)`).
        expected: usize,
    },
    /// `Board::stackup_dielectrics` contains a negative thickness.
    InvalidStackupDielectric {
        /// Zero-based index in `Board::stackup_dielectrics`.
        index: usize,
        /// Invalid negative thickness.
        thickness: Nm,
    },
    /// `Board::board_thickness` is non-positive.
    InvalidBoardThickness {
        /// Invalid board thickness.
        thickness: Nm,
    },
    /// Pad `die_length` is negative.
    InvalidPadDieLength {
        /// Name of the offending pad.
        pad: String,
        /// Invalid negative die length.
        die_length: Nm,
    },

    /// Two entries in `Board::diff_pairs` share the same [`DiffPairId`].
    DuplicateDiffPairId {
        /// Duplicated differential pair identifier.
        id: DiffPairId,
    },
    /// **Differential Pair** has identical positive and negative net IDs (`pos == neg`).
    DiffPairSameNet {
        /// Offending differential pair identifier.
        id: DiffPairId,
        /// Duplicated net identifier.
        net: NetId,
    },
    /// **Differential Pair** references a [`NetId`] not present in `Board::nets`.
    UnknownDiffPairNet {
        /// Offending differential pair identifier.
        id: DiffPairId,
        /// Unknown net identifier.
        net: NetId,
    },
    /// A [`NetId`] belongs to more than one **Differential Pair**.
    NetInMultipleDiffPairs {
        /// Offending net identifier.
        net: NetId,
        /// First differential pair claiming the net.
        first: DiffPairId,
        /// Second differential pair claiming the net.
        second: DiffPairId,
    },
    /// **Differential Pair** has an invalid routing target or constraint bound.
    InvalidDiffPairRule {
        /// Offending differential pair identifier.
        id: DiffPairId,
        /// Human-readable reason for the failure.
        reason: &'static str,
    },
    /// **Differential Pair** rule has an empty or unknown `LayerSet`.
    InvalidDiffPairLayer {
        /// Offending differential pair identifier.
        id: DiffPairId,
        /// Unknown layer identifier (`None` when `LayerSet::Some(vec![])`).
        layer: Option<LayerId>,
    },

    /// `LengthRule` references an unknown [`NetId`].
    UnknownLengthRuleNet {
        /// Rule name.
        rule: String,
        /// Unknown net identifier.
        net: NetId,
    },
    /// `LengthRule` has an empty or unknown `LayerSet`.
    InvalidLengthRuleLayer {
        /// Rule name.
        rule: String,
        /// Unknown layer identifier (`None` when `LayerSet::Some(vec![])`).
        layer: Option<LayerId>,
    },
    /// `LengthRule` has negative or misordered `min`/`opt`/`max` bounds.
    InvalidLengthRuleBounds {
        /// Rule name.
        rule: String,
        /// Human-readable reason for the failure.
        reason: &'static str,
    },

    /// `SkewRule` references an unknown [`DiffPairId`].
    UnknownSkewRuleDiffPair {
        /// Rule name.
        rule: String,
        /// Unknown differential pair identifier.
        diff_pair: DiffPairId,
    },
    /// `SkewRule` (`SkewScope::Group`) references an unknown [`NetId`].
    UnknownSkewRuleNet {
        /// Rule name.
        rule: String,
        /// Unknown net identifier.
        net: NetId,
    },
    /// `SkewRule` (`SkewScope::Group`) has fewer than 2 distinct nets or duplicate net IDs.
    InvalidSkewRuleGroup {
        /// Rule name.
        rule: String,
        /// Human-readable reason for the failure.
        reason: &'static str,
    },
    /// `SkewRule` has an empty or unknown `LayerSet`.
    InvalidSkewRuleLayer {
        /// Rule name.
        rule: String,
        /// Unknown layer identifier (`None` when `LayerSet::Some(vec![])`).
        layer: Option<LayerId>,
    },
    /// `SkewRule` has negative or misordered `min`/`opt`/`max` bounds.
    InvalidSkewRuleBounds {
        /// Rule name.
        rule: String,
        /// Human-readable reason for the failure.
        reason: &'static str,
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
            Self::InvalidPadClearance { pad, clearance } => write!(
                f,
                "pad '{pad}' clearance must be non-negative (got {clearance})"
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
            Self::UnknownCopperGraphicLayer { index, layer } => write!(
                f,
                "copper_graphic[{index}] references unknown layer {layer}"
            ),
            Self::InvalidCopperGraphicWidth { index, width } => write!(
                f,
                "copper_graphic[{index}] stroke width must be non-negative (got {width})"
            ),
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
            Self::InvalidLayerThickness { layer, thickness } => write!(
                f,
                "copper layer {layer} thickness must be positive (got {thickness})"
            ),
            Self::InvalidStackupDielectricsLength { found, expected } => write!(
                f,
                "stackup_dielectrics has {found} entries; expected 0 or {expected}"
            ),
            Self::InvalidStackupDielectric { index, thickness } => write!(
                f,
                "stackup_dielectrics[{index}] must be non-negative (got {thickness})"
            ),
            Self::InvalidBoardThickness { thickness } => {
                write!(f, "board_thickness must be positive (got {thickness})")
            }
            Self::InvalidPadDieLength { pad, die_length } => write!(
                f,
                "pad '{pad}' die_length must be non-negative (got {die_length})"
            ),
            Self::DuplicateDiffPairId { id } => {
                write!(f, "duplicate differential pair id {id}")
            }
            Self::DiffPairSameNet { id, net } => {
                write!(
                    f,
                    "differential pair {id} has identical pos and neg net {net}"
                )
            }
            Self::UnknownDiffPairNet { id, net } => {
                write!(f, "differential pair {id} references unknown net {net}")
            }
            Self::NetInMultipleDiffPairs { net, first, second } => write!(
                f,
                "net {net} belongs to multiple differential pairs ({first} and {second})"
            ),
            Self::InvalidDiffPairRule { id, reason } => {
                write!(f, "differential pair {id} has invalid rule: {reason}")
            }
            Self::InvalidDiffPairLayer { id, layer } => match layer {
                Some(l) => write!(
                    f,
                    "differential pair {id} rule references unknown layer {l}"
                ),
                None => write!(f, "differential pair {id} rule has an empty layer set"),
            },
            Self::UnknownLengthRuleNet { rule, net } => {
                write!(f, "length rule '{rule}' references unknown net {net}")
            }
            Self::InvalidLengthRuleLayer { rule, layer } => match layer {
                Some(l) => write!(f, "length rule '{rule}' references unknown layer {l}"),
                None => write!(f, "length rule '{rule}' has an empty layer set"),
            },
            Self::InvalidLengthRuleBounds { rule, reason } => {
                write!(f, "length rule '{rule}' has invalid bounds: {reason}")
            }
            Self::UnknownSkewRuleDiffPair { rule, diff_pair } => write!(
                f,
                "skew rule '{rule}' references unknown differential pair {diff_pair}"
            ),
            Self::UnknownSkewRuleNet { rule, net } => {
                write!(f, "skew rule '{rule}' references unknown net {net}")
            }
            Self::InvalidSkewRuleGroup { rule, reason } => {
                write!(f, "skew rule '{rule}' has invalid group: {reason}")
            }
            Self::InvalidSkewRuleLayer { rule, layer } => match layer {
                Some(l) => write!(f, "skew rule '{rule}' references unknown layer {l}"),
                None => write!(f, "skew rule '{rule}' has an empty layer set"),
            },
            Self::InvalidSkewRuleBounds { rule, reason } => {
                write!(f, "skew rule '{rule}' has invalid bounds: {reason}")
            }
        }
    }
}

impl std::error::Error for BoardValidationError {}

impl Board {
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
        let layer_ids = self.validate_layers()?;
        self.validate_outline()?;
        let floors = self.validate_design_rules()?;
        let net_ids = self.validate_nets(floors)?;
        self.validate_pads(&layer_ids, &net_ids)?;
        self.validate_keepouts(&layer_ids)?;
        self.validate_zones(&layer_ids, &net_ids)?;
        self.validate_copper_graphics(&layer_ids)?;
        let diff_pair_ids = self.validate_diff_pairs(&layer_ids, &net_ids)?;
        self.validate_length_rules(&layer_ids, &net_ids)?;
        self.validate_skew_rules(&layer_ids, &net_ids, &diff_pair_ids)?;
        Ok(())
    }

    fn validate_layers(&self) -> Result<HashSet<LayerId>, BoardValidationError> {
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
            if let Some(t) = layer.thickness
                && t <= Nm::ZERO
            {
                return Err(BoardValidationError::InvalidLayerThickness {
                    layer: layer.id,
                    thickness: t,
                });
            }
            layer_ids.insert(layer.id);
            prev_layer = Some(layer.id);
        }
        let expected_dielectrics = self.layers.len().saturating_sub(1);
        if !self.stackup_dielectrics.is_empty()
            && self.stackup_dielectrics.len() != expected_dielectrics
        {
            return Err(BoardValidationError::InvalidStackupDielectricsLength {
                found: self.stackup_dielectrics.len(),
                expected: expected_dielectrics,
            });
        }
        for (index, &thickness) in self.stackup_dielectrics.iter().enumerate() {
            if thickness < Nm::ZERO {
                return Err(BoardValidationError::InvalidStackupDielectric { index, thickness });
            }
        }
        if let Some(thickness) = self.board_thickness
            && thickness <= Nm::ZERO
        {
            return Err(BoardValidationError::InvalidBoardThickness { thickness });
        }
        Ok(layer_ids)
    }

    fn validate_outline(&self) -> Result<(), BoardValidationError> {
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
        Ok(())
    }

    fn validate_design_rules(&self) -> Result<ValidatedRuleFloors, BoardValidationError> {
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
        if let Some(min_hc) = self.rules.min_hole_clearance
            && min_hc < Nm::ZERO
        {
            return Err(BoardValidationError::InvalidDesignRule {
                field: "min_hole_clearance",
                value: min_hc,
            });
        }
        if let Some(min_h2h) = self.rules.min_hole_to_hole
            && min_h2h < Nm::ZERO
        {
            return Err(BoardValidationError::InvalidDesignRule {
                field: "min_hole_to_hole",
                value: min_h2h,
            });
        }
        if let Some(min_mvd) = self.rules.min_microvia_diameter
            && min_mvd <= Nm::ZERO
        {
            return Err(BoardValidationError::InvalidDesignRule {
                field: "min_microvia_diameter",
                value: min_mvd,
            });
        }
        if let Some(min_mvdr) = self.rules.min_microvia_drill
            && min_mvdr <= Nm::ZERO
        {
            return Err(BoardValidationError::InvalidDesignRule {
                field: "min_microvia_drill",
                value: min_mvdr,
            });
        }
        let eff_min_mvd = self.rules.effective_min_microvia_diameter();
        let eff_min_mvdr = self.rules.effective_min_microvia_drill();
        if eff_min_mvdr >= eff_min_mvd {
            return Err(BoardValidationError::ViaDrillNotSmallerThanDiameter {
                via_drill: eff_min_mvdr,
                via_diameter: eff_min_mvd,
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
        Ok(ValidatedRuleFloors {
            min_via_diameter: eff_min_vd,
            min_via_drill: eff_min_vdr,
            min_via_annular_ring: eff_min_ar,
        })
    }

    fn validate_nets(
        &self,
        floors: ValidatedRuleFloors,
    ) -> Result<HashSet<NetId>, BoardValidationError> {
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
            if let Some(vd) = net.via_diameter
                && (vd <= Nm::ZERO || vd < floors.min_via_diameter)
            {
                return Err(BoardValidationError::InvalidNetRule {
                    net: net.id,
                    net_name: net.name.clone(),
                    field: "via_diameter",
                    value: vd,
                });
            }
            if let Some(vdr) = net.via_drill
                && (vdr <= Nm::ZERO || vdr < floors.min_via_drill)
            {
                return Err(BoardValidationError::InvalidNetRule {
                    net: net.id,
                    net_name: net.name.clone(),
                    field: "via_drill",
                    value: vdr,
                });
            }
            if net.via_diameter.is_some() || net.via_drill.is_some() {
                let eff_vd = net.via_diameter.unwrap_or(self.rules.via_diameter);
                let eff_vdr = net.via_drill.unwrap_or(self.rules.via_drill);
                if eff_vdr >= eff_vd {
                    return Err(BoardValidationError::InvalidNetRule {
                        net: net.id,
                        net_name: net.name.clone(),
                        field: if net.via_drill.is_some() {
                            "via_drill"
                        } else {
                            "via_diameter"
                        },
                        value: if net.via_drill.is_some() {
                            eff_vdr
                        } else {
                            eff_vd
                        },
                    });
                }
                let eff_ar = Nm((eff_vd.0 - eff_vdr.0) / 2);
                if eff_ar < floors.min_via_annular_ring {
                    return Err(BoardValidationError::InvalidNetRule {
                        net: net.id,
                        net_name: net.name.clone(),
                        field: if net.via_diameter.is_some() {
                            "via_diameter"
                        } else {
                            "via_drill"
                        },
                        value: if net.via_diameter.is_some() {
                            eff_vd
                        } else {
                            eff_vdr
                        },
                    });
                }
            }
        }
        Ok(net_ids)
    }

    fn validate_pads(
        &self,
        layer_ids: &HashSet<LayerId>,
        net_ids: &HashSet<NetId>,
    ) -> Result<(), BoardValidationError> {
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
            if let Err(err) = validate_layer_set(&pad.layers, layer_ids) {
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
                && !drill.is_positive()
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
            if let Some(clearance) = pad.clearance
                && clearance < Nm::ZERO
            {
                return Err(BoardValidationError::InvalidPadClearance {
                    pad: pad.name.clone(),
                    clearance,
                });
            }
            if pad.die_length < Nm::ZERO {
                return Err(BoardValidationError::InvalidPadDieLength {
                    pad: pad.name.clone(),
                    die_length: pad.die_length,
                });
            }
        }
        Ok(())
    }

    fn validate_keepouts(&self, layer_ids: &HashSet<LayerId>) -> Result<(), BoardValidationError> {
        // 6. Keepouts: layer references, active restrictions, positive rect, polygon validity & rect enclosure.
        for keepout in &self.keepouts {
            if let Err(err) = validate_layer_set(&keepout.layers, layer_ids) {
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
        Ok(())
    }

    fn validate_zones(
        &self,
        layer_ids: &HashSet<LayerId>,
        net_ids: &HashSet<NetId>,
    ) -> Result<(), BoardValidationError> {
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

    fn validate_copper_graphics(
        &self,
        layer_ids: &HashSet<LayerId>,
    ) -> Result<(), BoardValidationError> {
        // 8. Copper graphics: valid layer, non-negative segment width, non-degenerate polygon.
        for (index, cg) in self.copper_graphics.iter().enumerate() {
            if !layer_ids.contains(&cg.layer) {
                return Err(BoardValidationError::UnknownCopperGraphicLayer {
                    index,
                    layer: cg.layer,
                });
            }
            match &cg.shape {
                CopperGraphicShape::Segment { width, .. } => {
                    if *width < Nm::ZERO {
                        return Err(BoardValidationError::InvalidCopperGraphicWidth {
                            index,
                            width: *width,
                        });
                    }
                }
                CopperGraphicShape::Polygon(poly) => {
                    validate_polygon(poly, || format!("copper_graphic[{index}]"))?;
                }
            }
        }
        Ok(())
    }

    fn validate_diff_pairs(
        &self,
        layer_ids: &HashSet<LayerId>,
        net_ids: &HashSet<NetId>,
    ) -> Result<HashSet<DiffPairId>, BoardValidationError> {
        let mut dp_ids = HashSet::with_capacity(self.diff_pairs.len());
        let mut net_owner: std::collections::HashMap<NetId, DiffPairId> =
            std::collections::HashMap::with_capacity(self.diff_pairs.len() * 2);

        for dp in &self.diff_pairs {
            if !dp_ids.insert(dp.id) {
                return Err(BoardValidationError::DuplicateDiffPairId { id: dp.id });
            }
            if dp.pos == dp.neg {
                return Err(BoardValidationError::DiffPairSameNet {
                    id: dp.id,
                    net: dp.pos,
                });
            }
            for net in [dp.pos, dp.neg] {
                if !net_ids.contains(&net) {
                    return Err(BoardValidationError::UnknownDiffPairNet { id: dp.id, net });
                }
                if let Some(&first) = net_owner.get(&net) {
                    return Err(BoardValidationError::NetInMultipleDiffPairs {
                        net,
                        first,
                        second: dp.id,
                    });
                }
                net_owner.insert(net, dp.id);
            }
            if dp.trace_width <= Nm::ZERO {
                return Err(BoardValidationError::InvalidDiffPairRule {
                    id: dp.id,
                    reason: "trace_width must be positive",
                });
            }
            if dp.coupled_gap <= Nm::ZERO {
                return Err(BoardValidationError::InvalidDiffPairRule {
                    id: dp.id,
                    reason: "coupled_gap must be positive",
                });
            }
            if dp.via_gap <= Nm::ZERO {
                return Err(BoardValidationError::InvalidDiffPairRule {
                    id: dp.id,
                    reason: "via_gap must be positive",
                });
            }
            if let Some(intra) = dp.intra_pair_clearance
                && intra < Nm::ZERO
            {
                return Err(BoardValidationError::InvalidDiffPairRule {
                    id: dp.id,
                    reason: "intra_pair_clearance must be non-negative",
                });
            }
            for gap_rule in &dp.gap_rules {
                validate_diff_pair_gap_rule(dp.id, gap_rule, layer_ids)?;
            }
            for unc_rule in &dp.uncoupled_rules {
                if let Err(err) = validate_layer_set(&unc_rule.layers, layer_ids) {
                    return Err(BoardValidationError::InvalidDiffPairLayer {
                        id: dp.id,
                        layer: match err {
                            LayerSetError::Empty => None,
                            LayerSetError::Unknown(l) => Some(l),
                        },
                    });
                }
                if unc_rule.max < Nm::ZERO {
                    return Err(BoardValidationError::InvalidDiffPairRule {
                        id: dp.id,
                        reason: "diff_pair_uncoupled max must be non-negative",
                    });
                }
            }
        }
        Ok(dp_ids)
    }

    fn validate_length_rules(
        &self,
        layer_ids: &HashSet<LayerId>,
        net_ids: &HashSet<NetId>,
    ) -> Result<(), BoardValidationError> {
        for rule in &self.length_rules {
            if let Err(err) = validate_layer_set(&rule.layers, layer_ids) {
                return Err(BoardValidationError::InvalidLengthRuleLayer {
                    rule: rule.name.clone(),
                    layer: match err {
                        LayerSetError::Empty => None,
                        LayerSetError::Unknown(l) => Some(l),
                    },
                });
            }
            for &net in &rule.nets {
                if !net_ids.contains(&net) {
                    return Err(BoardValidationError::UnknownLengthRuleNet {
                        rule: rule.name.clone(),
                        net,
                    });
                }
            }
            if let Err(reason) = validate_min_opt_max(rule.min, rule.opt, rule.max) {
                return Err(BoardValidationError::InvalidLengthRuleBounds {
                    rule: rule.name.clone(),
                    reason,
                });
            }
        }
        Ok(())
    }

    fn validate_skew_rules(
        &self,
        layer_ids: &HashSet<LayerId>,
        net_ids: &HashSet<NetId>,
        diff_pair_ids: &HashSet<DiffPairId>,
    ) -> Result<(), BoardValidationError> {
        for rule in &self.skew_rules {
            if let Err(err) = validate_layer_set(&rule.layers, layer_ids) {
                return Err(BoardValidationError::InvalidSkewRuleLayer {
                    rule: rule.name.clone(),
                    layer: match err {
                        LayerSetError::Empty => None,
                        LayerSetError::Unknown(l) => Some(l),
                    },
                });
            }
            match &rule.scope {
                SkewScope::IntraPair(dp_id) => {
                    if !diff_pair_ids.contains(dp_id) {
                        return Err(BoardValidationError::UnknownSkewRuleDiffPair {
                            rule: rule.name.clone(),
                            diff_pair: *dp_id,
                        });
                    }
                }
                SkewScope::Group(nets) => {
                    if nets.len() < 2 {
                        return Err(BoardValidationError::InvalidSkewRuleGroup {
                            rule: rule.name.clone(),
                            reason: "group must contain at least 2 distinct nets",
                        });
                    }
                    let mut seen = HashSet::with_capacity(nets.len());
                    for &net in nets {
                        if !net_ids.contains(&net) {
                            return Err(BoardValidationError::UnknownSkewRuleNet {
                                rule: rule.name.clone(),
                                net,
                            });
                        }
                        if !seen.insert(net) {
                            return Err(BoardValidationError::InvalidSkewRuleGroup {
                                rule: rule.name.clone(),
                                reason: "group contains duplicate net ids",
                            });
                        }
                    }
                }
            }
            if let Err(reason) = validate_min_opt_max(rule.min, rule.opt, rule.max) {
                return Err(BoardValidationError::InvalidSkewRuleBounds {
                    rule: rule.name.clone(),
                    reason,
                });
            }
        }
        Ok(())
    }
}

fn validate_diff_pair_gap_rule(
    id: DiffPairId,
    rule: &DiffPairGapRule,
    layer_ids: &HashSet<LayerId>,
) -> Result<(), BoardValidationError> {
    if let Err(err) = validate_layer_set(&rule.layers, layer_ids) {
        return Err(BoardValidationError::InvalidDiffPairLayer {
            id,
            layer: match err {
                LayerSetError::Empty => None,
                LayerSetError::Unknown(l) => Some(l),
            },
        });
    }
    if let Err(reason) = validate_min_opt_max(rule.min, rule.opt, rule.max) {
        return Err(BoardValidationError::InvalidDiffPairRule { id, reason });
    }
    Ok(())
}

fn validate_min_opt_max(
    min: Option<Nm>,
    opt: Option<Nm>,
    max: Option<Nm>,
) -> Result<(), &'static str> {
    if min.is_some_and(|v| v < Nm::ZERO) {
        return Err("min must be non-negative");
    }
    if opt.is_some_and(|v| v < Nm::ZERO) {
        return Err("opt must be non-negative");
    }
    if max.is_some_and(|v| v < Nm::ZERO) {
        return Err("max must be non-negative");
    }
    if let (Some(lo), Some(mid)) = (min, opt)
        && lo > mid
    {
        return Err("min must be <= opt");
    }
    if let (Some(mid), Some(hi)) = (opt, max)
        && mid > hi
    {
        return Err("opt must be <= max");
    }
    if let (Some(lo), Some(hi)) = (min, max)
        && lo > hi
    {
        return Err("min must be <= max");
    }
    Ok(())
}

#[derive(Clone, Copy)]
struct ValidatedRuleFloors {
    min_via_diameter: Nm,
    min_via_drill: Nm,
    min_via_annular_ring: Nm,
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
    match &pad.shape {
        PadShape::Circle { diameter } => {
            if *diameter <= Nm::ZERO {
                return Err(err("circle diameter must be positive"));
            }
        }
        PadShape::Rect { width, height } => {
            if *width <= Nm::ZERO || *height <= Nm::ZERO {
                return Err(err("rect width and height must be positive"));
            }
        }
        PadShape::Oval { width, height } => {
            if *width <= Nm::ZERO || *height <= Nm::ZERO {
                return Err(err("oval width and height must be positive"));
            }
        }
        PadShape::RoundRect {
            width,
            height,
            corner_radius,
        } => {
            if *width <= Nm::ZERO || *height <= Nm::ZERO {
                return Err(err("roundrect width and height must be positive"));
            }
            if *corner_radius < Nm::ZERO {
                return Err(err("roundrect corner_radius must be non-negative"));
            }
            if corner_radius.0 > width.min(height).0 / 2 {
                return Err(err(
                    "roundrect corner_radius exceeds half of min(width, height)",
                ));
            }
        }
        PadShape::Polygons(polys) => {
            if polys.is_empty() {
                return Err(err("polygonal pad must contain at least one polygon"));
            }
            if polys
                .iter()
                .any(|p| !p.is_valid() || p.twice_signed_area_i128() == 0)
            {
                return Err(err(
                    "polygonal pad contains a degenerate polygon (< 3 vertices or zero area)",
                ));
            }
        }
    }
    Ok(())
}
