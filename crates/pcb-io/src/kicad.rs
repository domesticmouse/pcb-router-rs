//! KiCad 6/7/8/9/10 `.kicad_pcb` + `.kicad_pro` importer and surgical `.kicad_pcb` exporter.

mod dru;
mod elements;
mod export;
mod geometry;
mod rules;

pub use self::export::{KicadExportOptions, export_kicad_pcb_file, export_kicad_pcb_str};
pub use self::geometry::tessellate_arc_mm;

use std::collections::{BTreeMap, HashMap};
use std::fmt;
use std::fs;
use std::path::Path;

use pcb_core::spatial::IndexedFilledPolygon;
use pcb_core::{
    Board, BoardValidationError, CONTACT_EPS_NM, CopperGraphic, FilledPolygon, FilledZone, Keepout,
    Layer, LayerId, LayerSet, Nm, Pad, PadConnection, PadId, Point, Polygon, Rect, RoutingSolution,
    RuleSeverity, Track, Via, ViaInPadPolicy, ZoneOutline, pad_connectivity_bbox,
    pad_touches_track, pad_touches_via, pad_touches_zone_poly, track_touches_via,
    via_connectivity_bbox, via_touches_via, via_touches_zone_poly,
};

use crate::sexpr::{SExpr, SExprError, children_in, find_child_in, parse_sexpr};

use self::elements::{
    FootprintContext, NetRegistry, RawFilledZone, RawKeepout, RawPad, RawTrack, RawVia,
    RawZoneOutline, extract_footprint_ref, is_teardrop_zone, parse_copper_layers,
    parse_footprint_dnp_or_board_only, parse_keepout_zone, parse_kicad_bool_flag, parse_raw_pad,
    parse_stackup_thicknesses, parse_via_kind, parse_via_layers, parse_via_protection_override,
    parse_zone_connect_override, parse_zone_layers, parse_zone_pour_rules,
};
use self::geometry::{
    CopperGraphicCollector, DEFAULT_ARC_TOL_MM, MAX_ARC_STEPS, RawCopperGraphic,
    chain_open_segments_mm, collect_graphic_edge_cuts, collect_graphic_edge_cuts_slice,
    compute_edge_bounds_mm, compute_fallback_bounds_mm, parse_at_opt_rot, parse_pts_mm, parse_xy,
    sanitize_arc_tol_mm, tessellate_arc_mm_checked,
};
use self::rules::{RuleResolutionInput, resolve_design_rules};

/// Source of the active `DesignRules` used for a loaded KiCad board.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum RuleSource {
    /// Explicit caller overrides (for example, from `manifest.json`).
    Override,
    /// Sibling `.kicad_pro` JSON rules and netclasses.
    KicadPro,
    /// Legacy `.kicad_pcb` `(setup ...)` block.
    KicadPcbSetup,
    /// Conservative minimums inferred from the board's existing reference copper.
    InferredFromCopper,
    /// Built-in [`pcb_core::DesignRules::default`] fallback.
    Default,
}

impl fmt::Display for RuleSource {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Override => write!(f, "manifest/override"),
            Self::KicadPro => write!(f, ".kicad_pro"),
            Self::KicadPcbSetup => write!(f, ".kicad_pcb setup"),
            Self::InferredFromCopper => write!(f, "inferred from reference copper"),
            Self::Default => write!(f, "default"),
        }
    }
}

/// Optional per-net design rule overrides when loading a KiCad board.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct NetRuleOverride {
    /// Preferred **Routing Target** trace width override for this net.
    pub trace_width: Option<Nm>,
    /// Optional **DRC Floor** minimum trace width override for this net.
    pub min_trace_width: Option<Nm>,
    /// Preferred **Edge-to-Edge Clearance** override for this net.
    pub clearance: Option<Nm>,
    /// Preferred **Routing Target** via outer diameter override for this net.
    pub via_diameter: Option<Nm>,
    /// Preferred **Routing Target** via drill diameter override for this net.
    pub via_drill: Option<Nm>,
}

impl NetRuleOverride {
    /// Returns `true` when no per-net override fields are set.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.trace_width.is_none()
            && self.min_trace_width.is_none()
            && self.clearance.is_none()
            && self.via_diameter.is_none()
            && self.via_drill.is_none()
    }
}

/// Explicit **Differential Pair** declaration or override (additive on top of `MatchDpSuffix`,
/// replacing any auto-discovered pair touching `pos` or `neg`).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DiffPairOverride {
    /// Human-readable differential pair name.
    pub name: String,
    /// Positive leg net name.
    pub pos: String,
    /// Negative leg net name.
    pub neg: String,
    /// Optional **Routing Target** trace width override.
    pub trace_width: Option<Nm>,
    /// Optional **Routing Target** **Coupled Gap** override.
    pub coupled_gap: Option<Nm>,
    /// Optional **Routing Target** via gap override.
    pub via_gap: Option<Nm>,
    /// Optional hard minimum **Coupled Gap** (`DiffPairGapRule::min`).
    pub gap_min: Option<Nm>,
    /// Optional hard maximum **Coupled Gap** (`DiffPairGapRule::max`).
    pub gap_max: Option<Nm>,
    /// Optional hard maximum **Uncoupled Length** (`DiffPairUncoupledRule::max`).
    pub max_uncoupled: Option<Nm>,
    /// Optional DRC severity override (defaults to [`RuleSeverity::Error`]).
    pub severity: Option<RuleSeverity>,
}

/// Explicit **Effective Net Length** constraint override.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct LengthRuleOverride {
    /// Human-readable rule name.
    pub name: String,
    /// Net names governed by this length rule.
    pub nets: Vec<String>,
    /// Optional copper layer names (`None` = all layers).
    pub layers: Option<Vec<String>>,
    /// Optional minimum **Effective Net Length**.
    pub min: Option<Nm>,
    /// Optional target **Effective Net Length**.
    pub opt: Option<Nm>,
    /// Optional maximum **Effective Net Length**.
    pub max: Option<Nm>,
    /// Optional DRC severity override (defaults to [`RuleSeverity::Error`]).
    pub severity: Option<RuleSeverity>,
}

/// Explicit **Intra-Pair Skew** or **Group Skew** constraint override.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SkewRuleOverride {
    /// Human-readable rule name.
    pub name: String,
    /// Target **Differential Pair** name for **Intra-Pair Skew** (`None` = **Group Skew** via `nets`).
    pub diff_pair: Option<String>,
    /// Net names for **Group Skew** (when `diff_pair` is `None`).
    pub nets: Vec<String>,
    /// Optional copper layer names (`None` = all layers).
    pub layers: Option<Vec<String>>,
    /// Optional minimum skew magnitude.
    pub min: Option<Nm>,
    /// Optional target skew magnitude.
    pub opt: Option<Nm>,
    /// Optional maximum skew magnitude.
    pub max: Option<Nm>,
    /// Optional DRC severity override (defaults to [`RuleSeverity::Error`]).
    pub severity: Option<RuleSeverity>,
}

/// Optional per-rule overrides when loading a KiCad board.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct DesignRulesOverride {
    /// Preferred **Routing Target** trace width override.
    pub trace_width: Option<Nm>,
    /// Default **Edge-to-Edge Clearance** override.
    pub clearance: Option<Nm>,
    /// Preferred **Routing Target** via outer diameter override.
    pub via_diameter: Option<Nm>,
    /// Preferred **Routing Target** via drill diameter override.
    pub via_drill: Option<Nm>,
    /// Hard minimum **Signed Board Margin** override.
    pub edge_clearance: Option<Nm>,
    /// Optional **DRC Floor** minimum trace width override.
    pub min_trace_width: Option<Nm>,
    /// Optional **DRC Floor** minimum copper-to-copper **Edge-to-Edge Clearance** override.
    pub min_clearance: Option<Nm>,
    /// Optional **DRC Floor** minimum via outer diameter override.
    pub min_via_diameter: Option<Nm>,
    /// Optional **DRC Floor** minimum via drill diameter override.
    pub min_via_drill: Option<Nm>,
    /// Optional **DRC Floor** minimum via annular ring override.
    pub min_via_annular_ring: Option<Nm>,
    /// Optional **DRC Floor** minimum **Hole-to-Copper Clearance** override.
    pub min_hole_clearance: Option<Nm>,
    /// Optional **DRC Floor** minimum **Hole-to-Hole Clearance** override.
    pub min_hole_to_hole: Option<Nm>,
    /// Override for the board's granular via-in-pad policy (`VP-001`).
    pub via_in_pad: Option<ViaInPadPolicy>,
    /// Override for allowing **Blind/Buried Vias**.
    pub allow_blind_buried_vias: Option<bool>,
    /// Override for allowing **Microvias**.
    pub allow_microvias: Option<bool>,
    /// Optional **DRC Floor** minimum **Microvia** outer diameter override.
    pub min_microvia_diameter: Option<Nm>,
    /// Optional **DRC Floor** minimum **Microvia** drill diameter override.
    pub min_microvia_drill: Option<Nm>,
    /// Override for board-wide minimum resolved **Thermal Relief** spokes (`Some(0)` disables).
    pub min_resolved_spokes: Option<u8>,
    /// Override for whether **Via Transition Height** is included in **Effective Net Length**.
    pub use_height_for_length_calcs: Option<bool>,
    /// Explicit **Differential Pair** declarations / overrides (highest precedence).
    pub diff_pairs: Vec<DiffPairOverride>,
    /// Auto-discovered pair names or net names to exclude from differential-pair pairing.
    pub ignore_diff_pairs: Vec<String>,
    /// Explicit **Effective Net Length** rule overrides.
    pub length_rules: Vec<LengthRuleOverride>,
    /// Explicit **Intra-Pair Skew** / **Group Skew** rule overrides.
    pub skew_rules: Vec<SkewRuleOverride>,
    /// Per-net rule overrides keyed by KiCad net name, merged field-by-field on top of `.kicad_pro`.
    pub nets: BTreeMap<String, NetRuleOverride>,
}

impl DesignRulesOverride {
    /// Returns `true` when no board-level or per-net override fields are set.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.trace_width.is_none()
            && self.clearance.is_none()
            && self.via_diameter.is_none()
            && self.via_drill.is_none()
            && self.edge_clearance.is_none()
            && self.min_trace_width.is_none()
            && self.min_clearance.is_none()
            && self.min_via_diameter.is_none()
            && self.min_via_drill.is_none()
            && self.min_via_annular_ring.is_none()
            && self.min_hole_clearance.is_none()
            && self.min_hole_to_hole.is_none()
            && self.via_in_pad.is_none()
            && self.allow_blind_buried_vias.is_none()
            && self.allow_microvias.is_none()
            && self.min_microvia_diameter.is_none()
            && self.min_microvia_drill.is_none()
            && self.min_resolved_spokes.is_none()
            && self.use_height_for_length_calcs.is_none()
            && self.diff_pairs.is_empty()
            && self.ignore_diff_pairs.is_empty()
            && self.length_rules.is_empty()
            && self.skew_rules.is_empty()
            && self.nets.is_empty()
    }
}

/// Options controlling how a `.kicad_pcb` file is imported.
#[derive(Clone, Debug, Default)]
pub struct KicadLoadOptions {
    /// Override the board name (defaults to file stem or `"kicad_board"`).
    pub name: Option<String>,
    /// Explicit design rule overrides (highest priority over `.kicad_pro` / inference).
    pub rules_override: DesignRulesOverride,
    /// Net names to exclude from routing (their pads remain as unconnected copper obstacles).
    pub ignore_nets: Vec<String>,
    /// Maximum sagitta error in mm when tessellating KiCad arcs (default: `0.001` mm).
    pub arc_tolerance_mm: Option<f64>,
}

/// Post-expansion coordinate transform between KiCad millimeters (`+Y` down) and
/// canonical [`pcb_core::Point`] nanometers (`+Y` up).
///
/// Captures the exact `(min_x_mm, max_y_mm)` bounds used during import (including
/// any expansion required for out-of-outline pad centers or minimum board extent),
/// guaranteeing `0 nm` round-trip fidelity on `1 nm` KiCad inputs.
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct KicadCoordTransform {
    /// Post-expansion minimum KiCad X coordinate in millimeters (`x_board = x_kicad - min_x_mm`).
    pub min_x_mm: f64,
    /// Post-expansion maximum KiCad Y coordinate in millimeters (`y_board = max_y_mm - y_kicad`).
    pub max_y_mm: f64,
}

impl KicadCoordTransform {
    /// Convert a KiCad coordinate in millimeters (`+Y` down) to a canonical board [`Point`] (`+Y` up).
    #[inline]
    #[must_use]
    pub fn from_kicad_mm(&self, pt_mm: (f64, f64)) -> Point {
        Point::new(
            Nm::from_mm(pt_mm.0 - self.min_x_mm),
            Nm::from_mm(self.max_y_mm - pt_mm.1),
        )
    }

    /// Convert a canonical board [`Point`] (`+Y` up) back to KiCad millimeters (`+Y` down).
    #[inline]
    #[must_use]
    pub fn to_kicad_mm(&self, pt: Point) -> (f64, f64) {
        (self.min_x_mm + pt.x.as_mm(), self.max_y_mm - pt.y.as_mm())
    }
}

/// Net encoding style observed in the source `.kicad_pcb` file.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum KicadNetEncoding {
    /// KiCad 6–9 integer net IDs (`(net <u32>)`), mapping net name to KiCad net number.
    IntegerIds(BTreeMap<String, u32>),
    /// KiCad 10 name-based net references (`(net "<name>")`).
    ByName,
}

/// UUID token syntax used by the source `.kicad_pcb` format version.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum KicadUuidStyle {
    /// KiCad 6–7 unquoted `(tstamp <uuid>)` syntax (`format_version < 20240108`).
    Tstamp,
    /// KiCad 8–10 quoted `(uuid "<uuid>")` syntax (`format_version >= 20240108` or absent).
    Uuid,
}

/// Metadata collected while importing a `.kicad_pcb` file.
#[derive(Clone, Debug, PartialEq)]
pub struct KicadMetadata {
    /// Integer format version from `(version ...)`, if present.
    pub format_version: Option<u32>,
    /// Generator string from `(generator ...)`, if present.
    pub generator: Option<String>,
    /// Provenance of the resolved [`pcb_core::DesignRules`].
    pub rule_source: RuleSource,
    /// Number of footprints encountered in the board file.
    pub footprints_count: usize,
    /// Number of straight copper `(segment ...)` records imported.
    pub segments_count: usize,
    /// Number of curved copper `(arc ...)` records tessellated into tracks.
    pub arcs_count: usize,
    /// Number of reference vias imported.
    pub vias_count: usize,
    /// Number of non-teardrop copper pour zones encountered.
    pub copper_zones_count: usize,
    /// Number of filled copper polygons imported across all zones.
    pub filled_polygons_count: usize,
    /// Number of valid **Keepout** regions imported onto the board.
    pub keepouts_count: usize,
    /// Number of closed `Edge.Cuts` loops parsed (outer boundary plus cutouts).
    pub edge_cuts_loops: usize,
    /// Pre-expansion KiCad `Edge.Cuts` top-left `(min_x, min_y)` origin in millimeters.
    pub original_origin_mm: (f64, f64),
    /// Exact post-expansion coordinate transform used during import and round-trip export.
    pub coord_transform: KicadCoordTransform,
    /// Mapping from canonical [`LayerId`] to the original KiCad copper layer name.
    pub layer_names: BTreeMap<LayerId, String>,
    /// Net encoding style of the source `.kicad_pcb` (integer IDs for KiCad 6–9 vs. by-name for KiCad 10).
    pub net_encoding: KicadNetEncoding,
    /// UUID token style of the source `.kicad_pcb` (`tstamp` for KiCad 6–7 vs. `uuid` for KiCad 8–10).
    pub uuid_style: KicadUuidStyle,
}

/// Non-fatal diagnostic warning emitted while parsing a KiCad board file.
pub type ParseWarning = String;

/// Complete imported KiCad board: unrouted `Board` input plus the file's existing
/// `RoutingSolution` as a reference baseline.
#[derive(Clone, Debug)]
pub struct LoadedKicadBoard {
    /// Validated unrouted [`Board`] input ready for routing and DRC.
    pub board: Board,
    /// Existing copper tracks, vias, and **Filled Copper Zones** extracted from the file.
    pub reference: RoutingSolution,
    /// Import counts, format metadata, and rule provenance.
    pub metadata: KicadMetadata,
    /// Non-fatal import diagnostics (such as dropped degenerate polygons, oversized THT drills,
    /// or unsupported KiCad zone features).
    pub warnings: Vec<ParseWarning>,
}

/// Error returned when reading or importing a KiCad board fails.
#[derive(Debug, thiserror::Error)]
pub enum KicadError {
    /// Filesystem I/O error while reading or writing a `.kicad_pcb` file.
    #[error("I/O error: {context}: {source}")]
    Io {
        /// Contextual description of the failing I/O operation.
        context: String,
        /// Underlying OS I/O error.
        #[source]
        source: std::io::Error,
    },
    /// S-expression syntax error while parsing a `.kicad_pcb` file.
    #[error("{0}")]
    SExpr(#[from] SExprError),
    /// Structural `.kicad_pcb` format error (e.g., missing root `(kicad_pcb ...)`).
    #[error("invalid .kicad_pcb format: {0}")]
    InvalidFormat(String),
    /// Imported board failed [`Board::validate`] structural invariants.
    #[error("board validation failed: {0}")]
    Validation(#[from] BoardValidationError),
    /// Error while exporting a routed board back to `.kicad_pcb`.
    #[error("export error: {0}")]
    Export(String),
}

/// Load a `.kicad_pcb` file from disk, automatically picking up a sibling `.kicad_pro`
/// for design rules when present.
pub fn load_kicad_pcb_file(
    path: &Path,
    options: &KicadLoadOptions,
) -> Result<LoadedKicadBoard, KicadError> {
    let pcb_src = fs::read_to_string(path).map_err(|source| KicadError::Io {
        context: format!("failed to read {}", path.display()),
        source,
    })?;

    let pro_path = path.with_extension("kicad_pro");
    let mut pro_read_warning: Option<ParseWarning> = None;
    let pro_src = match fs::read_to_string(&pro_path) {
        Ok(src) => Some(src),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => None,
        Err(e) => {
            pro_read_warning = Some(format!(
                "failed to read sibling {}: {e}; .kicad_pro rules were not applied",
                pro_path.display()
            ));
            None
        }
    };

    let dru_path = path.with_extension("kicad_dru");
    let mut dru_read_warning: Option<ParseWarning> = None;
    let dru_src = match fs::read_to_string(&dru_path) {
        Ok(src) => Some(src),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => None,
        Err(e) => {
            dru_read_warning = Some(format!(
                "failed to read sibling {}: {e}; .kicad_dru rules were not applied",
                dru_path.display()
            ));
            None
        }
    };

    let mut opts = options.clone();
    if opts.name.is_none() {
        opts.name = path
            .file_stem()
            .and_then(|s| s.to_str())
            .map(ToOwned::to_owned);
    }

    let mut loaded =
        parse_kicad_pcb_str_with_dru(&pcb_src, pro_src.as_deref(), dru_src.as_deref(), &opts)?;

    if let Some(warning) = pro_read_warning {
        loaded.warnings.push(warning);
    }
    if let Some(warning) = dru_read_warning {
        loaded.warnings.push(warning);
    }

    Ok(loaded)
}

/// Intermediate raw geometry and metadata accumulated in KiCad coordinates (mm, +Y down)
/// before coordinate-frame normalization into canonical `Nm` (+Y up).
struct RawBoardCollector<'a> {
    layers: Vec<Layer>,
    layer_map: HashMap<String, LayerId>,
    net_registry: NetRegistry<'a>,
    arc_tol: f64,
    arc_cap_hits: usize,
    pad_warnings: usize,
    warnings: Vec<String>,
    edge_closed_loops_mm: Vec<Vec<(f64, f64)>>,
    edge_open_segs_mm: Vec<((f64, f64), (f64, f64))>,
    raw_pads: Vec<RawPad>,
    raw_keepouts: Vec<RawKeepout>,
    raw_tracks: Vec<RawTrack>,
    raw_vias: Vec<RawVia>,
    raw_zone_outlines: Vec<RawZoneOutline>,
    raw_filled_zones: Vec<RawFilledZone>,
    raw_copper_graphics: Vec<RawCopperGraphic>,
    copper_text_count: usize,
    footprints_count: usize,
    segments_count: usize,
    arcs_count: usize,
    copper_zones_count: usize,
    filled_polygons_count: usize,
}

struct ResolvedOutline {
    outline_rect: Rect,
    outline_polygon: Option<Polygon>,
    cutouts: Vec<Polygon>,
    edge_cuts_loops: usize,
    original_origin_mm: (f64, f64),
    coord_transform: KicadCoordTransform,
}

impl<'a> RawBoardCollector<'a> {
    fn new(
        layers: Vec<Layer>,
        layer_map: HashMap<String, LayerId>,
        net_registry: NetRegistry<'a>,
        arc_tol: f64,
        warnings: Vec<String>,
    ) -> Self {
        Self {
            layers,
            layer_map,
            net_registry,
            arc_tol,
            arc_cap_hits: 0,
            pad_warnings: 0,
            warnings,
            edge_closed_loops_mm: Vec::new(),
            edge_open_segs_mm: Vec::new(),
            raw_pads: Vec::new(),
            raw_keepouts: Vec::new(),
            raw_tracks: Vec::new(),
            raw_vias: Vec::new(),
            raw_zone_outlines: Vec::new(),
            raw_filled_zones: Vec::new(),
            raw_copper_graphics: Vec::new(),
            copper_text_count: 0,
            footprints_count: 0,
            segments_count: 0,
            arcs_count: 0,
            copper_zones_count: 0,
            filled_polygons_count: 0,
        }
    }

    fn collect_copper_graphics(&mut self, f: impl FnOnce(&mut CopperGraphicCollector<'_>)) {
        let mut cg_collector =
            CopperGraphicCollector::new(&self.layer_map, &self.layers, self.arc_tol);
        f(&mut cg_collector);
        self.arc_cap_hits += cg_collector.arc_cap_hits;
        self.copper_text_count += cg_collector.copper_text_count;
        self.raw_copper_graphics.extend(cg_collector.out);
    }

    fn collect_footprints(&mut self, root: &SExpr<'_>) {
        // Board-level Edge.Cuts graphics and *.Cu Copper Graphics.
        collect_graphic_edge_cuts(
            root,
            "gr_",
            None,
            self.arc_tol,
            &mut self.edge_closed_loops_mm,
            &mut self.edge_open_segs_mm,
            &mut self.arc_cap_hits,
        );
        self.collect_copper_graphics(|cg| cg.collect_root(root, "gr_"));

        // Footprints (KiCad 6-10 `footprint` and legacy KiCad 5 `module`).
        for fp in root
            .children_with_tag("footprint")
            .chain(root.children_with_tag("module"))
        {
            self.footprints_count += 1;
            let (fx, fy, frot) =
                parse_at_opt_rot(find_child_in(fp, "at")).unwrap_or((0.0, 0.0, 0.0));
            let refdes = extract_footprint_ref(fp, self.footprints_count);

            // Footprint-level Edge.Cuts graphics (e.g., connector cutouts or board outline modules)
            // and *.Cu Copper Graphics.
            collect_graphic_edge_cuts_slice(
                fp,
                "fp_",
                Some((fx, fy, frot)),
                self.arc_tol,
                &mut self.edge_closed_loops_mm,
                &mut self.edge_open_segs_mm,
                &mut self.arc_cap_hits,
            );
            self.collect_copper_graphics(|cg| cg.collect_slice(fp, "fp_", Some((fx, fy, frot))));

            let fp_zone_connect = parse_zone_connect_override(
                fp,
                &format!("footprint '{refdes}'"),
                &mut self.warnings,
            );
            let fp_clearance = elements::parse_clearance_override(fp);
            let fp_dnp_or_board_only = parse_footprint_dnp_or_board_only(fp);
            let fp_ctx = FootprintContext {
                refdes: &refdes,
                dnp_or_board_only: fp_dnp_or_board_only,
                pose: (fx, fy, frot),
                zone_connect: fp_zone_connect,
                clearance: fp_clearance,
            };

            for pad_expr in children_in(fp, "pad") {
                if let Some(rp) = parse_raw_pad(pad_expr, &fp_ctx, self) {
                    self.raw_pads.push(rp);
                }
            }

            // Footprint-level keepout zones (stored in board coordinates in .kicad_pcb).
            for (zi, zone) in children_in(fp, "zone").enumerate() {
                if let Some(ko) = parse_keepout_zone(
                    zone,
                    format!("{refdes}_KEEPOUT_{}", zi + 1),
                    &self.layer_map,
                    self.layers.len(),
                    self.arc_tol,
                    &mut self.arc_cap_hits,
                ) {
                    self.raw_keepouts.push(ko);
                }
            }
        }
    }

    fn collect_tracks(&mut self, root: &SExpr<'_>) {
        // Tracks: `(segment ...)` and `(arc ...)`.
        for seg in root.children_with_tag("segment") {
            let Some((x1, y1)) = parse_xy(find_child_in(seg, "start")) else {
                continue;
            };
            let Some((x2, y2)) = parse_xy(find_child_in(seg, "end")) else {
                continue;
            };
            let Some(width) = find_child_in(seg, "width").and_then(|w| w.get(1)?.as_f64()) else {
                continue;
            };
            let Some(layer_name) = find_child_in(seg, "layer").and_then(|l| l.get(1)?.as_atom())
            else {
                continue;
            };
            let Some(&layer) = self.layer_map.get(layer_name) else {
                continue;
            };
            let Some(net) = self.net_registry.resolve_expr(find_child_in(seg, "net")) else {
                continue;
            };
            self.segments_count += 1;
            self.raw_tracks.push(RawTrack {
                net,
                layer,
                start: (x1, y1),
                end: (x2, y2),
                width_mm: width,
            });
        }

        for arc in root.children_with_tag("arc") {
            let Some(start) = parse_xy(find_child_in(arc, "start")) else {
                continue;
            };
            let Some(mid) = parse_xy(find_child_in(arc, "mid")) else {
                continue;
            };
            let Some(end) = parse_xy(find_child_in(arc, "end")) else {
                continue;
            };
            let Some(width) = find_child_in(arc, "width").and_then(|w| w.get(1)?.as_f64()) else {
                continue;
            };
            let Some(layer_name) = find_child_in(arc, "layer").and_then(|l| l.get(1)?.as_atom())
            else {
                continue;
            };
            let Some(&layer) = self.layer_map.get(layer_name) else {
                continue;
            };
            let Some(net) = self.net_registry.resolve_expr(find_child_in(arc, "net")) else {
                continue;
            };
            self.arcs_count += 1;
            let (pts, cap_hit) = tessellate_arc_mm_checked(start, mid, end, self.arc_tol);
            if cap_hit {
                self.arc_cap_hits += 1;
            }
            for pair in pts.windows(2) {
                self.raw_tracks.push(RawTrack {
                    net,
                    layer,
                    start: pair[0],
                    end: pair[1],
                    width_mm: width,
                });
            }
        }
    }

    fn collect_vias(&mut self, root: &SExpr<'_>) {
        // Vias: `(via ...)`.
        for via in root.children_with_tag("via") {
            let Some((vx, vy)) = parse_xy(find_child_in(via, "at")) else {
                continue;
            };
            let Some(size) = find_child_in(via, "size").and_then(|s| s.get(1)?.as_f64()) else {
                continue;
            };
            let drill = find_child_in(via, "drill")
                .and_then(|d| d.get(1)?.as_f64())
                .unwrap_or(size * 0.5);
            let Some(net) = self.net_registry.resolve_expr(find_child_in(via, "net")) else {
                continue;
            };
            let (start_layer, end_layer) = parse_via_layers(via, &self.layer_map, &self.layers);
            let protection_override = parse_via_protection_override(via);
            let kind = parse_via_kind(via);
            let remove_unused_layers =
                parse_kicad_bool_flag(via, "remove_unused_layers").unwrap_or(false);
            let keep_end_layers = parse_kicad_bool_flag(via, "keep_end_layers").unwrap_or(false);
            self.raw_vias.push(RawVia {
                net,
                pos: (vx, vy),
                diameter_mm: size,
                drill_mm: drill,
                start_layer,
                end_layer,
                protection_override,
                kind,
                remove_unused_layers,
                keep_end_layers,
            });
        }
    }

    fn collect_zones(&mut self, root: &SExpr<'_>) {
        // Zones: keepout zones & copper pour zones.
        for (zi, zone) in root.children_with_tag("zone").enumerate() {
            if find_child_in(zone, "keepout").is_some() {
                if let Some(ko) = parse_keepout_zone(
                    zone,
                    format!("KEEPOUT_{}", zi + 1),
                    &self.layer_map,
                    self.layers.len(),
                    self.arc_tol,
                    &mut self.arc_cap_hits,
                ) {
                    self.raw_keepouts.push(ko);
                }
                continue;
            }

            let Some(zone_layer_set) = parse_zone_layers(zone, &self.layer_map, self.layers.len())
            else {
                continue;
            };

            // Copper pour or teardrop zone.
            let Some(net) = self.net_registry.resolve_expr(find_child_in(zone, "net")) else {
                continue;
            };

            let teardrop = is_teardrop_zone(zone);
            let raw_clearance_mm = find_child_in(zone, "connect_pads")
                .and_then(|cp| find_child_in(cp, "clearance"))
                .and_then(|c| c.get(1)?.as_f64());
            let filled_clearance_mm = if teardrop { None } else { raw_clearance_mm };
            if !teardrop {
                self.copper_zones_count += 1;

                let zone_desc = format!("zone #{zi} ({net})");
                let pour_rules = parse_zone_pour_rules(zone, &zone_desc, &mut self.warnings);

                if let Some(poly_expr) = find_child_in(zone, "polygon")
                    && let Some(pts_expr) = find_child_in(poly_expr, "pts")
                {
                    let pts = parse_pts_mm(pts_expr, self.arc_tol, &mut self.arc_cap_hits);
                    for l in &self.layers {
                        if zone_layer_set.contains(l.id) {
                            self.raw_zone_outlines.push(RawZoneOutline {
                                net,
                                layer: l.id,
                                pts: pts.clone(),
                                clearance_mm: pour_rules.clearance_mm,
                                priority: pour_rules.priority,
                                pad_connection: pour_rules.pad_connection,
                                min_thickness_mm: pour_rules.min_thickness_mm,
                                thermal_gap_mm: pour_rules.thermal_gap_mm,
                                thermal_bridge_width_mm: pour_rules.thermal_bridge_width_mm,
                                island_removal: pour_rules.island_removal,
                                min_resolved_spokes: pour_rules.min_resolved_spokes,
                            });
                        }
                    }
                }
            }

            // Group filled polygons by layer in deterministic stackup order.
            let mut fills_by_layer: BTreeMap<LayerId, Vec<Vec<(f64, f64)>>> = BTreeMap::new();
            for fp in children_in(zone, "filled_polygon") {
                let fill_layer = match find_child_in(fp, "layer") {
                    Some(layer_expr) => layer_expr
                        .get(1)
                        .and_then(SExpr::as_atom)
                        .and_then(|name| self.layer_map.get(name).copied()),
                    None => match &zone_layer_set {
                        LayerSet::Single(l) => Some(*l),
                        LayerSet::Some(v) => v.first().copied(),
                        LayerSet::All => self.layers.first().map(|l| l.id),
                    },
                };
                let Some(layer) = fill_layer else {
                    continue;
                };
                if let Some(pts_expr) = find_child_in(fp, "pts") {
                    let pts = parse_pts_mm(pts_expr, self.arc_tol, &mut self.arc_cap_hits);
                    if pts.len() >= 3 {
                        self.filled_polygons_count += 1;
                        fills_by_layer.entry(layer).or_default().push(pts);
                    }
                }
            }
            let zone_kind = if teardrop {
                pcb_core::FilledZoneKind::Teardrop
            } else {
                pcb_core::FilledZoneKind::Pour
            };
            for (layer, polys) in fills_by_layer {
                self.raw_filled_zones.push(RawFilledZone {
                    net,
                    layer,
                    kind: zone_kind,
                    clearance_mm: filled_clearance_mm,
                    polys,
                });
            }
        }
    }

    fn resolve_board_outline_and_transform(&mut self) -> ResolvedOutline {
        // Chain Edge.Cuts segments into closed loops and determine coordinate bounds.
        let mut all_edge_loops = std::mem::take(&mut self.edge_closed_loops_mm);
        let chained = chain_open_segments_mm(&self.edge_open_segs_mm, 0.05);
        all_edge_loops.extend(chained);

        let (mut min_x, mut min_y, mut max_x, mut max_y) = compute_edge_bounds_mm(&all_edge_loops)
            .unwrap_or_else(|| {
                self.warnings.push(
                    "no closed Edge.Cuts outline found; deriving bounding box from pads/tracks"
                        .into(),
                );
                compute_fallback_bounds_mm(&self.raw_pads, &self.raw_tracks, &self.raw_vias)
            });

        let original_origin_mm = (min_x, min_y);

        // Ensure every pad center lies inside the board bounding Rect so `Board::validate()` passes.
        for rp in &self.raw_pads {
            min_x = min_x.min(rp.pos.0);
            max_x = max_x.max(rp.pos.0);
            min_y = min_y.min(rp.pos.1);
            max_y = max_y.max(rp.pos.1);
        }
        if (max_x - min_x) < 0.1 {
            max_x = min_x + 10.0;
        }
        if (max_y - min_y) < 0.1 {
            max_y = min_y + 10.0;
        }

        let coord_transform = KicadCoordTransform {
            min_x_mm: min_x,
            max_y_mm: max_y,
        };
        let map_pt = |pt_mm: (f64, f64)| -> Point { coord_transform.from_kicad_mm(pt_mm) };

        let outline_rect = Rect::new(
            Point::nm(0, 0),
            Point::new(Nm::from_mm(max_x - min_x), Nm::from_mm(max_y - min_y)),
        );

        // Classify mapped Edge.Cuts loops into outer polygon and interior cutouts.
        let mut mapped_loops: Vec<Polygon> = all_edge_loops
            .iter()
            .map(|pts| Polygon::new(pts.iter().copied().map(&map_pt).collect()))
            .filter(|p| p.is_valid() && p.area_sq_nm() > 1e10) // > 0.01 mm²
            .collect();
        mapped_loops.sort_by(|a, b| {
            b.area_sq_nm()
                .partial_cmp(&a.area_sq_nm())
                .unwrap_or(std::cmp::Ordering::Equal)
        });

        let edge_cuts_loops = mapped_loops.len();
        let mut outline_polygon: Option<Polygon> = None;
        let mut cutouts: Vec<Polygon> = Vec::new();

        if let Some(outer) = mapped_loops.first() {
            let is_exact_rect = outer.is_axis_aligned_rect(2_000).is_some_and(|r| {
                r.min.x.0.abs() <= 2_000
                    && r.min.y.0.abs() <= 2_000
                    && (r.max.x.0 - outline_rect.max.x.0).abs() <= 2_000
                    && (r.max.y.0 - outline_rect.max.y.0).abs() <= 2_000
            });
            if !is_exact_rect {
                outline_polygon = Some(outer.clone());
            }
            for inner in mapped_loops.iter().skip(1) {
                if let Some(v0) = inner.vertices.first().copied()
                    && outer.contains_point(v0)
                {
                    cutouts.push(inner.clone());
                }
            }
        }

        ResolvedOutline {
            outline_rect,
            outline_polygon,
            cutouts,
            edge_cuts_loops,
            original_origin_mm,
            coord_transform,
        }
    }

    fn materialize_board_and_reference(
        mut self,
        root: &SExpr<'_>,
        kicad_pro_json: Option<&str>,
        kicad_dru_src: Option<&str>,
        options: &KicadLoadOptions,
        outline: ResolvedOutline,
    ) -> Result<LoadedKicadBoard, KicadError> {
        let format_version = root.find_child("version").and_then(|v| v.get(1)?.as_u32());
        let generator = root
            .find_child("generator")
            .and_then(|g| g.get(1)?.as_atom())
            .map(ToOwned::to_owned);

        let (mut nets, net_name_map, net_encoding) = self.net_registry.into_parts();
        let coord_transform = outline.coord_transform;
        let map_pt = |pt_mm: (f64, f64)| -> Point { coord_transform.from_kicad_mm(pt_mm) };

        // Convert pads, keepouts, zones, tracks, and vias to canonical `Nm`.
        let mut oversized_tht_count = 0usize;
        let mut oversized_tht_samples: Vec<String> = Vec::new();
        let mut teardrop_pads: Vec<PadId> = Vec::new();
        let mut pads: Vec<Pad> = self
            .raw_pads
            .into_iter()
            .enumerate()
            .map(|(i, rp)| {
                let pad_id = PadId(i as u32 + 1);
                if rp.teardrops_enabled {
                    teardrop_pads.push(pad_id);
                }
                if rp.is_plated_tht
                    && let Some(drill) = rp.drill
                    && drill.max_extent() > rp.shape.max_extent()
                {
                    oversized_tht_count += 1;
                    if oversized_tht_samples.len() < 5 {
                        oversized_tht_samples.push(rp.name.clone());
                    }
                }
                Pad {
                    id: pad_id,
                    name: rp.name,
                    identity: rp.identity,
                    property: rp.property,
                    mask_layers: rp.mask_layers,
                    position: map_pt(rp.pos),
                    copper_offset: rp.copper_offset,
                    shape: rp.shape,
                    rotation_mdeg: rp.rotation_mdeg,
                    layers: rp.layers,
                    net: rp.net,
                    drill: rp.drill,
                    zone_connect: rp.zone_connect,
                    clearance: rp.clearance,
                    die_length: rp.die_length,
                    remove_unused_layers: rp.remove_unused_layers,
                    keep_end_layers: rp.keep_end_layers,
                }
            })
            .collect();
        if oversized_tht_count > 0 {
            self.warnings.push(format!(
                "{oversized_tht_count} plated THT pad(s) have drill diameter larger than pad size (e.g. {})",
                oversized_tht_samples.join(", ")
            ));
        }

        let mut keepouts: Vec<Keepout> = Vec::with_capacity(self.raw_keepouts.len());
        for rk in self.raw_keepouts {
            let poly = Polygon::new(rk.pts.into_iter().map(&map_pt).collect());
            if poly.is_degenerate() {
                self.warnings.push(format!(
                    "dropped degenerate keepout '{}' (vertices: {})",
                    rk.name,
                    poly.vertices.len()
                ));
                continue;
            }
            let rect = poly.bbox().expect("non-degenerate polygon has bbox");
            let polygon = if poly.is_axis_aligned_rect(2_000).is_some() {
                None
            } else {
                Some(poly)
            };
            keepouts.push(Keepout {
                name: rk.name,
                rect,
                polygon,
                layers: rk.layers,
                restrictions: rk.restrictions,
            });
        }

        let mut zones: Vec<ZoneOutline> = Vec::with_capacity(self.raw_zone_outlines.len());
        for rz in self.raw_zone_outlines {
            let outline = Polygon::new(rz.pts.into_iter().map(&map_pt).collect());
            if outline.is_degenerate() {
                self.warnings.push(format!(
                    "dropped degenerate zone outline on {} for {} (vertices: {})",
                    rz.layer,
                    rz.net,
                    outline.vertices.len()
                ));
                continue;
            }
            zones.push(ZoneOutline {
                net: rz.net,
                layer: rz.layer,
                outline,
                clearance: Nm::from_mm(rz.clearance_mm),
                priority: rz.priority,
                pad_connection: rz.pad_connection,
                min_thickness: Nm::from_mm(rz.min_thickness_mm),
                thermal_gap: Nm::from_mm(rz.thermal_gap_mm),
                thermal_bridge_width: Nm::from_mm(rz.thermal_bridge_width_mm),
                island_removal: rz.island_removal,
                min_resolved_spokes: rz.min_resolved_spokes,
            });
        }

        let tracks: Vec<Track> = self
            .raw_tracks
            .iter()
            .map(|rt| Track {
                net: rt.net,
                layer: rt.layer,
                start: map_pt(rt.start),
                end: map_pt(rt.end),
                width: Nm::from_mm(rt.width_mm),
            })
            .collect();

        let mut vias: Vec<Via> = self
            .raw_vias
            .iter()
            .map(|rv| Via {
                net: rv.net,
                position: map_pt(rv.pos),
                diameter: Nm::from_mm(rv.diameter_mm),
                drill: Nm::from_mm(rv.drill_mm),
                start_layer: rv.start_layer,
                end_layer: rv.end_layer,
                protection: None,
                kind: rv.kind,
                flashed_layers: None,
                remove_unused_layers: rv.remove_unused_layers,
                keep_end_layers: rv.keep_end_layers,
            })
            .collect();

        let filled_zones: Vec<FilledZone> = self
            .raw_filled_zones
            .into_iter()
            .map(|fz| FilledZone {
                net: fz.net,
                layer: fz.layer,
                kind: fz.kind,
                clearance: fz.clearance_mm.map(Nm::from_mm).filter(|&c| c > Nm::ZERO),
                polygons: fz
                    .polys
                    .into_iter()
                    .map(|pts| Polygon::new(pts.into_iter().map(&map_pt).collect()))
                    .filter(Polygon::is_valid)
                    .map(FilledPolygon::solid)
                    .collect(),
            })
            .collect();

        // Strip unconnected inner layers on `(remove_unused_layers yes)` THT pads and vias
        // into fixed flashed layer sets (`Pad::layers` and `Via::flashed_layers`).
        strip_unused_layers(
            &self.layers,
            &mut pads,
            &mut vias,
            &tracks,
            &zones,
            &filled_zones,
        );

        // Parse board stackup copper & dielectric thicknesses and nominal board thickness.
        let (stackup_dielectrics, board_thickness) =
            parse_stackup_thicknesses(root, &mut self.layers, &self.layer_map);

        // Determine design rules (override > .kicad_dru > .kicad_pro > .kicad_pcb setup > inferred > default).
        let resolved_rules = resolve_design_rules(
            &RuleResolutionInput {
                root,
                kicad_pro_json,
                kicad_dru_src,
                overrides: &options.rules_override,
                layers: &self.layers,
                tracks: &tracks,
                vias: &vias,
                net_name_map: &net_name_map,
            },
            &mut nets,
            &mut self.warnings,
        );
        let rules = resolved_rules.rules;
        let rule_source = resolved_rules.source;

        // Resolve per-via protection overrides against the board's finalized default `via_protection`.
        for (via, rv) in vias.iter_mut().zip(self.raw_vias.iter()) {
            via.protection = rv.protection_override.resolve(rules.via_protection);
        }

        let board_name = options
            .name
            .clone()
            .unwrap_or_else(|| "kicad_board".to_string());

        let mut copper_graphics: Vec<CopperGraphic> =
            Vec::with_capacity(self.raw_copper_graphics.len());
        for raw_cg in self.raw_copper_graphics {
            match raw_cg {
                RawCopperGraphic::Segment {
                    layer,
                    start,
                    end,
                    width_mm,
                } => {
                    copper_graphics.push(CopperGraphic::segment(
                        layer,
                        map_pt(start),
                        map_pt(end),
                        Nm::from_mm(width_mm.max(0.0)),
                    ));
                }
                RawCopperGraphic::Polygon { layer, pts } => {
                    let poly = Polygon::new(pts.into_iter().map(&map_pt).collect());
                    if !poly.is_degenerate() {
                        copper_graphics.push(CopperGraphic::polygon(layer, poly));
                    }
                }
            }
        }

        let board = Board {
            name: board_name,
            outline: outline.outline_rect,
            outline_polygon: outline.outline_polygon,
            cutouts: outline.cutouts,
            layers: self.layers,
            stackup_dielectrics,
            board_thickness,
            nets,
            pads,
            keepouts,
            copper_graphics,
            zones,
            teardrop_pads,
            diff_pairs: resolved_rules.diff_pairs,
            length_rules: resolved_rules.length_rules,
            skew_rules: resolved_rules.skew_rules,
            rules,
        };

        let mut outside_count = 0usize;
        let mut outside_samples: Vec<&str> = Vec::new();
        for pad in &board.pads {
            if !board.contains_point(pad.position) {
                outside_count += 1;
                if outside_samples.len() < 5 {
                    outside_samples.push(&pad.name);
                }
            }
        }
        if outside_count > 0 {
            self.warnings.push(format!(
                "{outside_count} pad(s) lie outside the Edge.Cuts substrate (e.g. {})",
                outside_samples.join(", ")
            ));
        }

        board.validate()?;

        let reference = RoutingSolution {
            tracks,
            vias,
            zones: filled_zones,
        };

        let layer_names: BTreeMap<LayerId, String> = board
            .layers
            .iter()
            .map(|layer| (layer.id, layer.name.clone()))
            .collect();
        let uuid_style = if format_version.is_some_and(|v| v < 20240108) {
            KicadUuidStyle::Tstamp
        } else {
            KicadUuidStyle::Uuid
        };

        let metadata = KicadMetadata {
            format_version,
            generator,
            rule_source,
            footprints_count: self.footprints_count,
            segments_count: self.segments_count,
            arcs_count: self.arcs_count,
            vias_count: reference.vias.len(),
            copper_zones_count: self.copper_zones_count,
            filled_polygons_count: self.filled_polygons_count,
            keepouts_count: board.keepouts.len(),
            edge_cuts_loops: outline.edge_cuts_loops,
            original_origin_mm: outline.original_origin_mm,
            coord_transform,
            layer_names,
            net_encoding,
            uuid_style,
        };

        Ok(LoadedKicadBoard {
            board,
            reference,
            metadata,
            warnings: self.warnings,
        })
    }
}

/// Parse a `.kicad_pcb` string (and optional sibling `.kicad_pro` JSON string) into a
/// `Board` + reference `RoutingSolution`.
pub fn parse_kicad_pcb_str(
    pcb_src: &str,
    kicad_pro_json: Option<&str>,
    options: &KicadLoadOptions,
) -> Result<LoadedKicadBoard, KicadError> {
    parse_kicad_pcb_str_with_dru(pcb_src, kicad_pro_json, None, options)
}

/// Parse a `.kicad_pcb` string together with optional sibling `.kicad_pro` JSON and
/// `.kicad_dru` custom-rules S-expression text into a `Board` + reference `RoutingSolution`.
pub fn parse_kicad_pcb_str_with_dru(
    pcb_src: &str,
    kicad_pro_json: Option<&str>,
    kicad_dru_src: Option<&str>,
    options: &KicadLoadOptions,
) -> Result<LoadedKicadBoard, KicadError> {
    let root = parse_sexpr(pcb_src)?;
    if root.tag() != Some("kicad_pcb") {
        return Err(KicadError::InvalidFormat(format!(
            "expected root tag 'kicad_pcb', found {:?}",
            root.tag()
        )));
    }

    let mut warnings = Vec::new();
    let arc_tol = sanitize_arc_tol_mm(options.arc_tolerance_mm.unwrap_or(DEFAULT_ARC_TOL_MM));

    // 1. Parse copper layers.
    let (layers, layer_map) = parse_copper_layers(&root, &mut warnings);

    // 2. Parse nets (KiCad 6-9 top-level `(net <id> "<name>")`; KiCad 10 registers
    //    name-based `(net "<name>")` entries on demand from pads/tracks/vias/zones).
    let mut net_registry = NetRegistry::new(&options.ignore_nets);
    for net_expr in root.children_with_tag("net") {
        let Some(k_num) = net_expr.get(1).and_then(SExpr::as_u32) else {
            continue;
        };
        let name = net_expr.get(2).and_then(SExpr::as_atom).unwrap_or("");
        net_registry.register_declared(k_num, name);
    }

    // 3. Collect all raw geometry in KiCad coordinates (mm, +Y down) first so we can
    //    compute the board bounding box and flip Y cleanly into +Y up `Nm`.
    let mut collector = RawBoardCollector::new(layers, layer_map, net_registry, arc_tol, warnings);
    collector.collect_footprints(&root);
    collector.collect_tracks(&root);
    collector.collect_vias(&root);
    collector.collect_zones(&root);

    if collector.arc_cap_hits > 0 {
        collector.warnings.push(format!(
            "{} arc/circle primitive(s) hit the {MAX_ARC_STEPS}-step tessellation cap at tolerance {}mm; chord error may exceed tolerance",
            collector.arc_cap_hits, collector.arc_tol
        ));
    }
    if collector.copper_text_count > 0 {
        collector.warnings.push(format!(
            "ignored {} copper text primitive(s) (gr_text/fp_text/gr_textbox) on *.Cu; stroke-font copper text is not enforced",
            collector.copper_text_count
        ));
    }

    // 4. Chain Edge.Cuts segments into closed loops and determine coordinate bounds.
    let outline = collector.resolve_board_outline_and_transform();

    // 5. Convert collected primitives into canonical `Nm`, resolve rules, and validate.
    collector.materialize_board_and_reference(
        &root,
        kicad_pro_json,
        kicad_dru_src,
        options,
        outline,
    )
}

/// Convert a sorted, deduplicated layer list into the most compact [`LayerSet`].
pub(super) fn layer_list_to_set(mut kept: Vec<LayerId>, total_layers: usize) -> LayerSet {
    kept.sort_unstable();
    kept.dedup();
    if total_layers > 0 && kept.len() == total_layers {
        LayerSet::All
    } else if kept.len() == 1 {
        LayerSet::Single(kept[0])
    } else {
        LayerSet::Some(kept)
    }
}

/// Strip unconnected inner (and optionally outer) layers on imported `(remove_unused_layers yes)`
/// plated THT pads and vias into fixed flashed layer sets (`Pad::layers` and `Via::flashed_layers`).
fn strip_unused_layers(
    layers: &[Layer],
    pads: &mut [Pad],
    vias: &mut [Via],
    tracks: &[Track],
    zones: &[ZoneOutline],
    filled_zones: &[FilledZone],
) {
    let any_pad = pads.iter().any(|p| p.remove_unused_layers);
    let any_via = vias.iter().any(|v| v.remove_unused_layers);
    if !any_pad && !any_via {
        return;
    }

    let top_layer = layers.first().map(|l| l.id);
    let bottom_layer = layers.last().map(|l| l.id);
    let total_layers = layers.len();

    // Pre-index valid filled zone polygons once for contact checks, and track which
    // `(net, layer)` pairs have populated `filled_polygon` geometry so `ZoneOutline`
    // fallback only applies to unfilled zones (e.g., after `StripForRefill`).
    let indexed_zones: Vec<(pcb_core::NetId, LayerId, IndexedFilledPolygon<'_>)> = filled_zones
        .iter()
        .flat_map(|fz| {
            fz.polygons
                .iter()
                .filter(|p| p.is_valid())
                .map(move |p| (fz.net, fz.layer, IndexedFilledPolygon::new(p)))
        })
        .collect();
    let has_filled_zone_for = |net: pcb_core::NetId, lid: LayerId| -> bool {
        indexed_zones
            .iter()
            .any(|(znet, zlayer, _)| *znet == net && *zlayer == lid)
    };

    let contact_eps = Nm(CONTACT_EPS_NM.ceil() as i64);

    // 1. Strip unconnected layers on plated THT pads with `(remove_unused_layers yes)`.
    for pad in pads.iter_mut() {
        if pad.drill.is_none() || !pad.remove_unused_layers {
            continue;
        }
        let pad_bbox = pad_connectivity_bbox(pad, contact_eps);
        let mut kept: Vec<LayerId> = Vec::new();
        let mut end_fallback: Vec<LayerId> = Vec::new();

        for layer in layers {
            let lid = layer.id;
            if !pad.layers.contains(lid) {
                continue;
            }
            let is_end = Some(lid) == top_layer || Some(lid) == bottom_layer;
            if is_end {
                end_fallback.push(lid);
            }
            let connected = pad.net.is_some_and(|net| {
                let single_layer = [lid];
                let zone_connected = if has_filled_zone_for(net, lid) {
                    indexed_zones.iter().any(|(znet, zlayer, ipoly)| {
                        *znet == net
                            && *zlayer == lid
                            && pad_touches_zone_poly(pad, pad_bbox, lid, ipoly)
                    })
                } else {
                    zones.iter().any(|zo| {
                        zo.net == net
                            && zo.layer == lid
                            && zo.effective_pad_connection(pad) != PadConnection::None
                            && zo.outline.contains_point(pad.position)
                    })
                };
                tracks
                    .iter()
                    .any(|tr| tr.net == net && tr.layer == lid && pad_touches_track(pad, tr))
                    || vias
                        .iter()
                        .any(|v| v.net == net && pad_touches_via(pad, v, &single_layer))
                    || zone_connected
            });
            if (pad.keep_end_layers && is_end) || connected {
                kept.push(lid);
            }
        }

        // `Board::validate()` requires every pad to retain at least one layer.
        if kept.is_empty() {
            if !end_fallback.is_empty() {
                kept = end_fallback;
            } else {
                continue;
            }
        }
        pad.layers = layer_list_to_set(kept, total_layers);
    }

    // 2. Strip unconnected layers on vias with `(remove_unused_layers yes)`.
    //    Snapshot vias first so stacked/overlapping same-net via-to-via connections are visible.
    let via_snapshot: Vec<Via> = if any_via { vias.to_vec() } else { Vec::new() };
    for (vi, via) in vias.iter_mut().enumerate() {
        if !via.remove_unused_layers {
            continue;
        }
        let lo = via.start_layer.min(via.end_layer);
        let hi = via.start_layer.max(via.end_layer);
        let via_bbox = via_connectivity_bbox(via, contact_eps);
        let mut kept: Vec<LayerId> = Vec::new();

        for layer in layers {
            let lid = layer.id;
            if !via.spans_layer(lid) {
                continue;
            }
            let is_end = lid == lo || lid == hi;
            let single_layer = [lid];
            let zone_connected = if has_filled_zone_for(via.net, lid) {
                indexed_zones.iter().any(|(znet, zlayer, ipoly)| {
                    *znet == via.net
                        && *zlayer == lid
                        && via_touches_zone_poly(via, via_bbox, lid, ipoly)
                })
            } else {
                zones.iter().any(|zo| {
                    zo.net == via.net && zo.layer == lid && zo.outline.contains_point(via.position)
                })
            };
            let connected = tracks
                .iter()
                .any(|tr| tr.net == via.net && tr.layer == lid && track_touches_via(tr, via))
                || pads
                    .iter()
                    .any(|p| p.net == Some(via.net) && pad_touches_via(p, via, &single_layer))
                || via_snapshot.iter().enumerate().any(|(vj, other)| {
                    vj != vi && other.net == via.net && via_touches_via(via, other, &single_layer)
                })
                || zone_connected;
            if (via.keep_end_layers && is_end) || connected {
                kept.push(lid);
            }
        }

        via.flashed_layers = Some(layer_list_to_set(kept, total_layers));
    }
}

#[cfg(test)]
mod tests {
    use std::error::Error as _;

    use super::*;

    #[test]
    fn kicad_error_display_and_source_chaining() {
        let io_err = KicadError::Io {
            context: "failed to read foo.kicad_pcb".to_string(),
            source: std::io::Error::new(std::io::ErrorKind::NotFound, "not found"),
        };
        assert_eq!(
            io_err.to_string(),
            "I/O error: failed to read foo.kicad_pcb: not found"
        );
        let io_source = io_err
            .source()
            .expect("KicadError::Io must expose Error::source()")
            .downcast_ref::<std::io::Error>()
            .expect("KicadError::Io source must downcast to std::io::Error");
        assert_eq!(io_source.kind(), std::io::ErrorKind::NotFound);

        let missing_err = load_kicad_pcb_file(
            Path::new("/nonexistent-dir-for-kicad-io-test/missing.kicad_pcb"),
            &KicadLoadOptions::default(),
        )
        .expect_err("missing .kicad_pcb file must return KicadError::Io");
        assert!(matches!(missing_err, KicadError::Io { .. }));
        let missing_io = missing_err
            .source()
            .expect("load_kicad_pcb_file I/O error must expose Error::source()")
            .downcast_ref::<std::io::Error>()
            .expect("load_kicad_pcb_file I/O error source must downcast to std::io::Error");
        assert_eq!(missing_io.kind(), std::io::ErrorKind::NotFound);

        let sexpr_inner = SExprError {
            line: 7,
            message: "unterminated quoted string".to_string(),
        };
        let sexpr_err: KicadError = sexpr_inner.clone().into();
        assert_eq!(
            sexpr_err.to_string(),
            "s-expr parse error at line 7: unterminated quoted string"
        );
        let sexpr_source = sexpr_err
            .source()
            .expect("KicadError::SExpr must expose Error::source()");
        assert_eq!(
            sexpr_source.downcast_ref::<SExprError>(),
            Some(&sexpr_inner)
        );

        let fmt_err = KicadError::InvalidFormat("missing root kicad_pcb".to_string());
        assert_eq!(
            fmt_err.to_string(),
            "invalid .kicad_pcb format: missing root kicad_pcb"
        );
        assert!(fmt_err.source().is_none());

        let val_inner = BoardValidationError::EmptyLayers;
        let val_err: KicadError = val_inner.clone().into();
        assert_eq!(
            val_err.to_string(),
            format!("board validation failed: {val_inner}")
        );
        let val_source = val_err
            .source()
            .expect("KicadError::Validation must expose Error::source()");
        assert_eq!(
            val_source.downcast_ref::<BoardValidationError>(),
            Some(&val_inner)
        );

        let exp_err = KicadError::Export("unmapped copper layer L9".to_string());
        assert_eq!(
            exp_err.to_string(),
            "export error: unmapped copper layer L9"
        );
        assert!(exp_err.source().is_none());
    }

    #[test]
    fn layer_list_to_set_compacts_empty_single_partial_and_all() {
        assert_eq!(layer_list_to_set(vec![], 0), LayerSet::Some(vec![]));
        assert_eq!(layer_list_to_set(vec![], 2), LayerSet::Some(vec![]));
        assert_eq!(
            layer_list_to_set(vec![LayerId(0)], 2),
            LayerSet::Single(LayerId(0))
        );
        assert_eq!(
            layer_list_to_set(vec![LayerId(0), LayerId(1)], 2),
            LayerSet::All
        );
        assert_eq!(
            layer_list_to_set(vec![LayerId(0), LayerId(2)], 4),
            LayerSet::Some(vec![LayerId(0), LayerId(2)])
        );
    }

    #[test]
    fn version_20240108_uses_uuid_style_and_copper_graphic_arc_cap_warns() {
        let pcb = r#"(kicad_pcb (version 20240108) (generator pcbnew)
            (layers (0 "F.Cu" signal) (31 "B.Cu" signal))
            (gr_rect (start 0 0) (end 250 250) (layer "Edge.Cuts"))
            (gr_circle (center 120 120) (end 220 120) (width 0.2) (layer "F.Cu"))
        )"#;
        let opts = KicadLoadOptions {
            arc_tolerance_mm: Some(1e-6),
            ..KicadLoadOptions::default()
        };
        let loaded = parse_kicad_pcb_str(pcb, None, &opts).expect("parse should succeed");
        assert_eq!(loaded.metadata.uuid_style, KicadUuidStyle::Uuid);
        assert!(
            loaded
                .warnings
                .iter()
                .any(|w| w.contains("arc/circle primitive(s) hit the")),
            "expected copper graphic arc cap warning, got {:?}",
            loaded.warnings
        );
    }

    fn make_four_layers() -> Vec<Layer> {
        vec![
            Layer::new(LayerId(0), "F.Cu"),
            Layer::new(LayerId(1), "In1.Cu"),
            Layer::new(LayerId(2), "In2.Cu"),
            Layer::new(LayerId(3), "B.Cu"),
        ]
    }

    fn make_tht_pad(
        id: u32,
        pos: Point,
        net: Option<pcb_core::NetId>,
        keep_end_layers: bool,
    ) -> Pad {
        Pad {
            id: PadId(id),
            name: format!("P{id}"),
            identity: None,
            property: pcb_core::PadProperty::None,
            mask_layers: pcb_core::PadMaskSides::default(),
            position: pos,
            copper_offset: Point::ORIGIN,
            shape: pcb_core::PadShape::Circle {
                diameter: Nm::from_mm(1.6),
            },
            rotation_mdeg: 0,
            layers: LayerSet::All,
            net,
            drill: Some(pcb_core::DrillShape::Circle(Nm::from_mm(0.8))),
            zone_connect: None,
            clearance: None,
            die_length: Nm::ZERO,
            remove_unused_layers: true,
            keep_end_layers,
        }
    }

    fn make_via(pos: Point, net: pcb_core::NetId, keep_end_layers: bool) -> Via {
        Via {
            net,
            position: pos,
            diameter: Nm::from_mm(0.6),
            drill: Nm::from_mm(0.3),
            start_layer: LayerId(0),
            end_layer: LayerId(3),
            protection: None,
            kind: pcb_core::ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: true,
            keep_end_layers,
        }
    }

    fn rect_poly(x0: f64, y0: f64, x1: f64, y1: f64) -> Polygon {
        Polygon::new(vec![
            Point::mm(x0, y0),
            Point::mm(x1, y0),
            Point::mm(x1, y1),
            Point::mm(x0, y1),
        ])
    }

    #[test]
    fn strip_unused_layers_pad_only_and_via_only_early_return_and_smd_skip() {
        let layers = make_four_layers();
        let net1 = pcb_core::NetId(1);
        let p_pos = Point::mm(5.0, 5.0);

        // Pad-only (no vias): strips inner layers when only pad has remove_unused_layers.
        let mut smd_pad = make_tht_pad(1, p_pos, Some(net1), false);
        smd_pad.drill = None;
        smd_pad.layers = LayerSet::Single(LayerId(0));
        let mut tht_keep_all = make_tht_pad(3, p_pos, Some(net1), false);
        tht_keep_all.remove_unused_layers = false;
        let tht_pad = make_tht_pad(2, p_pos, Some(net1), true);
        let mut pads = vec![smd_pad, tht_pad, tht_keep_all];
        let mut vias = vec![];
        strip_unused_layers(&layers, &mut pads, &mut vias, &[], &[], &[]);
        assert_eq!(pads[0].layers, LayerSet::Single(LayerId(0)));
        assert_eq!(pads[1].layers, LayerSet::Some(vec![LayerId(0), LayerId(3)]));
        assert_eq!(pads[2].layers, LayerSet::All);

        // Via-only (no pads): strips inner layers when only via has remove_unused_layers.
        let mut pads = vec![];
        let mut vias = vec![make_via(p_pos, net1, true)];
        strip_unused_layers(&layers, &mut pads, &mut vias, &[], &[], &[]);
        assert_eq!(
            vias[0].flashed_layers,
            Some(LayerSet::Some(vec![LayerId(0), LayerId(3)]))
        );
    }

    #[test]
    fn strip_unused_layers_pad_connections_filled_unfilled_via_and_fallbacks() {
        let layers = make_four_layers();
        let net1 = pcb_core::NetId(1);
        let net2 = pcb_core::NetId(2);
        let p_pos = Point::mm(10.0, 10.0);

        // Pad with keep_end_layers=false, connected on:
        // - In1.Cu (1) via filled zone on net1 (while net2 also has a filled zone on In2.Cu)
        // - In2.Cu (2) via unfilled zone outline on net1 (with PadConnection::Thermal, vs PadConnection::None)
        // - B.Cu (3) via same-net via (while a different-net via exists on F.Cu)
        let pad = make_tht_pad(1, p_pos, Some(net1), false);
        let mut pad_no_conn_ends = make_tht_pad(2, Point::mm(50.0, 50.0), Some(net1), false);
        let mut pad_inner_only_no_conn = make_tht_pad(3, Point::mm(60.0, 60.0), Some(net1), false);
        pad_inner_only_no_conn.layers = LayerSet::Single(LayerId(1));

        let filled_zones = vec![
            FilledZone {
                net: net1,
                layer: LayerId(1),
                kind: pcb_core::FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(rect_poly(8.0, 8.0, 12.0, 12.0))],
            },
            // Different net on In2.Cu must NOT match pad's net1 or hide net1's unfilled outline!
            FilledZone {
                net: net2,
                layer: LayerId(2),
                kind: pcb_core::FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(rect_poly(8.0, 8.0, 12.0, 12.0))],
            },
            // Same net on F.Cu but far away must NOT connect pad on F.Cu.
            FilledZone {
                net: net1,
                layer: LayerId(0),
                kind: pcb_core::FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(rect_poly(30.0, 30.0, 35.0, 35.0))],
            },
        ];

        let mut zo_in2 = ZoneOutline::new(
            net1,
            LayerId(2),
            rect_poly(8.0, 8.0, 12.0, 12.0),
            Nm::from_mm(0.2),
        );
        zo_in2.pad_connection = pcb_core::PadConnection::Thermal;
        let mut zo_f_none = ZoneOutline::new(
            net1,
            LayerId(0),
            rect_poly(8.0, 8.0, 12.0, 12.0),
            Nm::from_mm(0.2),
        );
        zo_f_none.pad_connection = pcb_core::PadConnection::None;
        let zo_other_net = ZoneOutline::new(
            net2,
            LayerId(0),
            rect_poly(8.0, 8.0, 12.0, 12.0),
            Nm::from_mm(0.2),
        );
        let zo_far = ZoneOutline::new(
            net1,
            LayerId(3),
            rect_poly(30.0, 30.0, 35.0, 35.0),
            Nm::from_mm(0.2),
        );
        let zones = vec![zo_in2, zo_f_none, zo_other_net, zo_far];

        // Same-net blind via touching pad on B.Cu (3) only; different-net via on F.Cu (0).
        let mut v_same = make_via(p_pos, net1, false);
        v_same.remove_unused_layers = false;
        v_same.start_layer = LayerId(3);
        v_same.end_layer = LayerId(3);
        let mut v_other = make_via(p_pos, net2, false);
        v_other.remove_unused_layers = false;
        v_other.start_layer = LayerId(0);
        v_other.end_layer = LayerId(0);
        let mut vias = vec![v_same, v_other];

        // Pad with keep_end_layers=false and PadConnection::None on an unfilled zone should fall back to end_fallback.
        pad_no_conn_ends.zone_connect = Some(pcb_core::PadConnection::None);
        let mut pads = vec![pad, pad_no_conn_ends, pad_inner_only_no_conn];

        strip_unused_layers(&layers, &mut pads, &mut vias, &[], &zones, &filled_zones);

        // Pad 0: connected on In1.Cu (filled zone), In2.Cu (unfilled zone), B.Cu (same-net via); NOT F.Cu.
        assert_eq!(
            pads[0].layers,
            LayerSet::Some(vec![LayerId(1), LayerId(2), LayerId(3)])
        );
        // Pad 1: no connections -> falls back to end_fallback (F.Cu, B.Cu).
        assert_eq!(pads[1].layers, LayerSet::Some(vec![LayerId(0), LayerId(3)]));
        // Pad 2: no connections and no end layers in original pad.layers -> keeps original layer.
        assert_eq!(pads[2].layers, LayerSet::Single(LayerId(1)));

        // Also verify unfilled zone with PadConnection::None does NOT connect a pad on an inner layer.
        let mut pad_none = make_tht_pad(4, p_pos, Some(net1), true);
        pad_none.zone_connect = Some(pcb_core::PadConnection::None);
        let mut pads2 = vec![pad_none];
        let mut zo_in1_only = ZoneOutline::new(
            net1,
            LayerId(1),
            rect_poly(8.0, 8.0, 12.0, 12.0),
            Nm::from_mm(0.2),
        );
        zo_in1_only.pad_connection = pcb_core::PadConnection::Solid;
        strip_unused_layers(&layers, &mut pads2, &mut [], &[], &[zo_in1_only], &[]);
        assert_eq!(
            pads2[0].layers,
            LayerSet::Some(vec![LayerId(0), LayerId(3)])
        );
    }

    #[test]
    fn strip_unused_layers_via_connections_tracks_pads_vias_and_zones() {
        let layers = make_four_layers();
        let net1 = pcb_core::NetId(1);
        let net2 = pcb_core::NetId(2);
        let v_pos = Point::mm(20.0, 20.0);

        // Test 1: via connected via track on In1.Cu (and non-matching net/layer tracks ignored).
        let tracks = vec![
            Track {
                net: net1,
                layer: LayerId(1),
                start: Point::mm(15.0, 20.0),
                end: v_pos,
                width: Nm::from_mm(0.2),
            },
            Track {
                net: net2,
                layer: LayerId(2),
                start: Point::mm(15.0, 20.0),
                end: v_pos,
                width: Nm::from_mm(0.2),
            },
        ];
        let mut vias = vec![make_via(v_pos, net1, false)];
        strip_unused_layers(&layers, &mut [], &mut vias, &tracks, &[], &[]);
        assert_eq!(vias[0].flashed_layers, Some(LayerSet::Single(LayerId(1))));

        // Test 2: via connected via same-net pad on In2.Cu only (different-net pad on In1.Cu ignored).
        let mut p_same = make_tht_pad(1, v_pos, Some(net1), false);
        p_same.remove_unused_layers = false;
        p_same.layers = LayerSet::Single(LayerId(2));
        let mut p_other = make_tht_pad(2, v_pos, Some(net2), false);
        p_other.remove_unused_layers = false;
        p_other.layers = LayerSet::Single(LayerId(1));
        let mut pads = vec![p_same, p_other];
        let mut vias = vec![make_via(v_pos, net1, false)];
        strip_unused_layers(&layers, &mut pads, &mut vias, &[], &[], &[]);
        assert_eq!(vias[0].flashed_layers, Some(LayerSet::Single(LayerId(2))));

        // Test 3: via connected via stacked same-net via on In1.Cu (different-net via on In2.Cu ignored).
        let mut v_other_same = make_via(v_pos, net1, false);
        v_other_same.remove_unused_layers = false;
        v_other_same.start_layer = LayerId(1);
        v_other_same.end_layer = LayerId(1);
        let mut v_other_diff = make_via(v_pos, net2, false);
        v_other_diff.remove_unused_layers = false;
        v_other_diff.start_layer = LayerId(2);
        v_other_diff.end_layer = LayerId(2);
        let mut vias = vec![make_via(v_pos, net1, false), v_other_same, v_other_diff];
        strip_unused_layers(&layers, &mut [], &mut vias, &[], &[], &[]);
        assert_eq!(vias[0].flashed_layers, Some(LayerSet::Single(LayerId(1))));

        // Test 4: via connected via filled zone on In1.Cu and unfilled zone outline on In2.Cu,
        // ignoring different-net zones and far-away same-net zones.
        let filled_zones = vec![
            FilledZone {
                net: net1,
                layer: LayerId(1),
                kind: pcb_core::FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(rect_poly(18.0, 18.0, 22.0, 22.0))],
            },
            FilledZone {
                net: net2,
                layer: LayerId(0),
                kind: pcb_core::FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(rect_poly(18.0, 18.0, 22.0, 22.0))],
            },
            FilledZone {
                net: net1,
                layer: LayerId(3),
                kind: pcb_core::FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(rect_poly(40.0, 40.0, 45.0, 45.0))],
            },
        ];
        let zones = vec![
            ZoneOutline::new(
                net1,
                LayerId(2),
                rect_poly(18.0, 18.0, 22.0, 22.0),
                Nm::from_mm(0.2),
            ),
            ZoneOutline::new(
                net2,
                LayerId(0),
                rect_poly(18.0, 18.0, 22.0, 22.0),
                Nm::from_mm(0.2),
            ),
            ZoneOutline::new(
                net1,
                LayerId(0),
                rect_poly(40.0, 40.0, 45.0, 45.0),
                Nm::from_mm(0.2),
            ),
        ];
        let mut vias = vec![make_via(v_pos, net1, false)];
        strip_unused_layers(&layers, &mut [], &mut vias, &[], &zones, &filled_zones);
        assert_eq!(
            vias[0].flashed_layers,
            Some(LayerSet::Some(vec![LayerId(1), LayerId(2)]))
        );
    }

    #[test]
    fn load_kicad_pcb_file_warns_on_unreadable_invalid_utf8_sibling_pro() {
        let dir = std::env::temp_dir().join(format!(
            "pcb_io_invalid_utf8_pro_{}_{}",
            std::process::id(),
            "test"
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).expect("create temp dir");

        let pcb_path = dir.join("board.kicad_pcb");
        let pro_path = dir.join("board.kicad_pro");
        let minimal_pcb = r#"(kicad_pcb
          (version 20240108)
          (generator "pcbnew")
          (layers
            (0 "F.Cu" signal)
            (31 "B.Cu" signal)
            (44 "Edge.Cuts" user)
          )
          (net 0 "")
          (net 1 "SIG")
          (gr_rect (start 0 0) (end 10 10) (layer "Edge.Cuts"))
        )"#;
        fs::write(&pcb_path, minimal_pcb).expect("write .kicad_pcb");

        // Missing sibling .kicad_pro must not emit a read-error warning (kills NotFound guard mutant).
        let loaded_no_pro = load_kicad_pcb_file(&pcb_path, &KicadLoadOptions::default())
            .expect("board should load cleanly without sibling .kicad_pro");
        assert!(
            loaded_no_pro.warnings.is_empty(),
            "expected zero warnings when sibling .kicad_pro is absent, got: {:?}",
            loaded_no_pro.warnings
        );

        fs::write(&pro_path, [0xFFu8, 0xFE, 0xFD]).expect("write invalid UTF-8 .kicad_pro");

        let loaded = load_kicad_pcb_file(&pcb_path, &KicadLoadOptions::default())
            .expect("board should still load with warning");
        let _ = fs::remove_dir_all(&dir);

        assert!(
            loaded
                .warnings
                .iter()
                .any(|w| w.contains("board.kicad_pro") && w.contains("failed to read")),
            "expected warning for unreadable sibling .kicad_pro, got: {:?}",
            loaded.warnings
        );
    }

    #[test]
    fn raw_board_collector_metadata_via_drill_zone_clearance_and_outline_bounds() {
        // 1. Non-zero origin exact rect (5,7)..(15,17) with footprint, segment, arc, drill-less via,
        //    and zero-clearance filled zone.
        let pcb = r#"(kicad_pcb
          (version 20240108)
          (generator "pcbnew")
          (layers
            (0 "F.Cu" signal)
            (31 "B.Cu" signal)
            (44 "Edge.Cuts" user)
          )
          (net 0 "")
          (net 1 "SIG")
          (gr_rect (start 5 7) (end 15 17) (layer "Edge.Cuts"))
          (footprint "R_0603" (layer "F.Cu") (at 8 10)
            (property "Reference" "R1")
            (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net 1 "SIG"))
          )
          (segment (start 8 10) (end 12 10) (width 0.25) (layer "F.Cu") (net 1))
          (arc (start 8 12) (mid 10 13) (end 12 12) (width 0.25) (layer "F.Cu") (net 1))
          (via (at 10 10) (size 0.8) (layers "F.Cu" "B.Cu") (net 1))
          (zone (net 1) (net_name "SIG") (layer "F.Cu")
            (connect_pads (clearance 0))
            (polygon (pts (xy 6 8) (xy 14 8) (xy 14 16) (xy 6 16)))
            (filled_polygon (layer "F.Cu") (pts (xy 6 8) (xy 14 8) (xy 14 16) (xy 6 16)))
          )
        )"#;
        let loaded =
            parse_kicad_pcb_str(pcb, None, &KicadLoadOptions::default()).expect("valid board");
        assert_eq!(loaded.metadata.footprints_count, 1);
        assert_eq!(loaded.metadata.segments_count, 1);
        assert_eq!(loaded.metadata.arcs_count, 1);
        assert_eq!(loaded.reference.vias.len(), 1);
        assert_eq!(loaded.reference.vias[0].drill, Nm::from_mm(0.4));
        assert_eq!(loaded.reference.zones.len(), 1);
        assert_eq!(loaded.reference.zones[0].clearance, None);
        assert_eq!(loaded.board.outline.width(), Nm::from_mm(10.0));
        assert_eq!(loaded.board.outline.height(), Nm::from_mm(10.0));
        assert!(loaded.board.outline_polygon.is_none());
        assert_eq!(loaded.metadata.edge_cuts_loops, 1);

        // 2. Exact 0.1mm x 0.1mm Edge.Cuts loop (area == 1e10 nm^2): must NOT expand to 10mm
        //    and must be filtered out of edge_cuts_loops (strictly > 1e10 nm^2).
        let boundary_pcb = r#"(kicad_pcb
          (version 20240108)
          (layers (0 "F.Cu" signal) (44 "Edge.Cuts" user))
          (net 0 "")
          (gr_rect (start 0 0) (end 0.1 0.1) (layer "Edge.Cuts"))
        )"#;
        let boundary = parse_kicad_pcb_str(boundary_pcb, None, &KicadLoadOptions::default())
            .expect("boundary board");
        assert_eq!(boundary.board.outline.width(), Nm::from_mm(0.1));
        assert_eq!(boundary.board.outline.height(), Nm::from_mm(0.1));
        assert_eq!(boundary.metadata.edge_cuts_loops, 0);

        // 3. Sub-0.1mm Edge.Cuts loop at non-zero origin (5,7)..(5.05,7.05) must expand to 10mm x 10mm.
        let tiny_pcb = r#"(kicad_pcb
          (version 20240108)
          (layers (0 "F.Cu" signal) (44 "Edge.Cuts" user))
          (net 0 "")
          (gr_rect (start 5 7) (end 5.05 7.05) (layer "Edge.Cuts"))
        )"#;
        let tiny =
            parse_kicad_pcb_str(tiny_pcb, None, &KicadLoadOptions::default()).expect("tiny board");
        assert_eq!(tiny.board.outline.min, Point::ORIGIN);
        assert_eq!(tiny.board.outline.max, Point::mm(10.0, 10.0));
        assert_eq!(tiny.metadata.coord_transform.max_y_mm, 17.0);

        // 4. Rectangular Edge.Cuts with overhanging pad expands outline_rect beyond the Edge.Cuts
        //    loop, so outline_polygon must be preserved (kills max_y difference/division mutants).
        let overhang_pcb = r#"(kicad_pcb
          (version 20240108)
          (layers (0 "F.Cu" signal) (44 "Edge.Cuts" user))
          (net 0 "")
          (net 1 "SIG")
          (gr_rect (start 0 0) (end 10 10) (layer "Edge.Cuts"))
          (footprint "P1" (layer "F.Cu") (at 5 -5)
            (property "Reference" "J1")
            (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net 1 "SIG"))
          )
        )"#;
        let overhang = parse_kicad_pcb_str(overhang_pcb, None, &KicadLoadOptions::default())
            .expect("overhang board");
        assert_eq!(overhang.board.outline.height(), Nm::from_mm(15.0));
        assert!(overhang.board.outline_polygon.is_some());
    }
}
