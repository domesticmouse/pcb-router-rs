use std::collections::{HashMap, HashSet};
use std::fmt;
use std::fs;
use std::path::Path;

use pcb_core::{
    Board, DesignRules, FilledZone, Keepout, Layer, LayerId, LayerSet, Net, NetId, Nm, Pad, PadId,
    PadShape, Point, Polygon, Rect, RoutingSolution, Track, Via, ZoneOutline,
};

use crate::json::{JsonValue, parse_json};
use crate::sexpr::{SExpr, SExprError, children_in, find_child_in, parse_sexpr};

/// Source of the active `DesignRules` used for a loaded KiCad board.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum RuleSource {
    Override,
    KicadPro,
    KicadPcbSetup,
    InferredFromCopper,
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

/// Optional per-rule overrides when loading a KiCad board.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct DesignRulesOverride {
    pub trace_width: Option<Nm>,
    pub clearance: Option<Nm>,
    pub via_diameter: Option<Nm>,
    pub via_drill: Option<Nm>,
    pub edge_clearance: Option<Nm>,
    pub allow_via_in_pad: Option<bool>,
    pub allow_blind_buried_vias: Option<bool>,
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

/// Metadata collected while importing a `.kicad_pcb` file.
#[derive(Clone, Debug, PartialEq)]
pub struct KicadMetadata {
    pub format_version: Option<u32>,
    pub generator: Option<String>,
    pub rule_source: RuleSource,
    pub footprints_count: usize,
    pub segments_count: usize,
    pub arcs_count: usize,
    pub vias_count: usize,
    pub copper_zones_count: usize,
    pub filled_polygons_count: usize,
    pub keepouts_count: usize,
    pub edge_cuts_loops: usize,
    pub original_origin_mm: (f64, f64),
}

/// Complete imported KiCad board: unrouted `Board` input plus the file's existing
/// `RoutingSolution` as a reference baseline.
#[derive(Clone, Debug)]
pub struct LoadedKicadBoard {
    pub board: Board,
    pub reference: RoutingSolution,
    pub metadata: KicadMetadata,
    pub warnings: Vec<String>,
}

/// Error returned when reading or importing a KiCad board fails.
#[derive(Clone, Debug)]
pub enum KicadError {
    Io(String),
    SExpr(SExprError),
    InvalidFormat(String),
}

impl fmt::Display for KicadError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(msg) => write!(f, "I/O error: {msg}"),
            Self::SExpr(err) => write!(f, "{err}"),
            Self::InvalidFormat(msg) => write!(f, "invalid .kicad_pcb format: {msg}"),
        }
    }
}

impl std::error::Error for KicadError {}

impl From<SExprError> for KicadError {
    fn from(value: SExprError) -> Self {
        Self::SExpr(value)
    }
}

/// Load a `.kicad_pcb` file from disk, automatically picking up a sibling `.kicad_pro`
/// for design rules when present.
pub fn load_kicad_pcb_file(
    path: &Path,
    options: &KicadLoadOptions,
) -> Result<LoadedKicadBoard, KicadError> {
    let pcb_src = fs::read_to_string(path)
        .map_err(|e| KicadError::Io(format!("failed to read {}: {e}", path.display())))?;

    let pro_path = path.with_extension("kicad_pro");
    let pro_src = if pro_path.exists() {
        fs::read_to_string(&pro_path).ok()
    } else {
        None
    };

    let mut opts = options.clone();
    if opts.name.is_none() {
        opts.name = path
            .file_stem()
            .and_then(|s| s.to_str())
            .map(ToOwned::to_owned);
    }

    parse_kicad_pcb_str(&pcb_src, pro_src.as_deref(), &opts)
}

/// Parse a `.kicad_pcb` string (and optional sibling `.kicad_pro` JSON string) into a
/// `Board` + reference `RoutingSolution`.
pub fn parse_kicad_pcb_str(
    pcb_src: &str,
    kicad_pro_json: Option<&str>,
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
    let arc_tol = options.arc_tolerance_mm.unwrap_or(0.001).max(0.0001);

    let format_version = root.find_child("version").and_then(|v| v.get(1)?.as_u32());
    let generator = root
        .find_child("generator")
        .and_then(|g| g.get(1)?.as_atom())
        .map(ToOwned::to_owned);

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
    let mut edge_closed_loops_mm: Vec<Vec<(f64, f64)>> = Vec::new();
    let mut edge_open_segs_mm: Vec<((f64, f64), (f64, f64))> = Vec::new();

    // Footprints (KiCad 6-10 `footprint` and legacy KiCad 5 `module`).
    let mut raw_pads: Vec<RawPad> = Vec::new();
    let mut raw_keepouts: Vec<RawKeepout> = Vec::new();
    let mut footprints_count = 0usize;

    // Board-level Edge.Cuts graphics.
    collect_graphic_edge_cuts(
        &root,
        "gr_",
        None,
        arc_tol,
        &mut edge_closed_loops_mm,
        &mut edge_open_segs_mm,
    );

    for fp in root
        .children_with_tag("footprint")
        .chain(root.children_with_tag("module"))
    {
        footprints_count += 1;
        let (fx, fy, frot) = parse_at_opt_rot(find_child_in(fp, "at")).unwrap_or((0.0, 0.0, 0.0));
        let refdes = extract_footprint_ref(fp, footprints_count);

        // Footprint-level Edge.Cuts graphics (e.g., connector cutouts or board outline modules).
        collect_graphic_edge_cuts_slice(
            fp,
            "fp_",
            Some((fx, fy, frot)),
            arc_tol,
            &mut edge_closed_loops_mm,
            &mut edge_open_segs_mm,
        );

        for pad_expr in children_in(fp, "pad") {
            if let Some(rp) = parse_raw_pad(
                pad_expr,
                &refdes,
                (fx, fy, frot),
                &layer_map,
                layers.len(),
                &mut net_registry,
                &mut warnings,
            ) {
                raw_pads.push(rp);
            }
        }

        // Footprint-level keepout zones (stored in board coordinates in .kicad_pcb).
        for (zi, zone) in children_in(fp, "zone").enumerate() {
            if let Some(ko) = parse_keepout_zone(
                zone,
                format!("{refdes}_KEEPOUT_{}", zi + 1),
                &layer_map,
                layers.len(),
                arc_tol,
            ) {
                raw_keepouts.push(ko);
            }
        }
    }

    // Tracks: `(segment ...)` and `(arc ...)`.
    let mut raw_tracks: Vec<RawTrack> = Vec::new();
    let mut segments_count = 0usize;
    let mut arcs_count = 0usize;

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
        let Some(layer_name) = find_child_in(seg, "layer").and_then(|l| l.get(1)?.as_atom()) else {
            continue;
        };
        let Some(&layer) = layer_map.get(layer_name) else {
            continue;
        };
        let Some(net) = net_registry.resolve_expr(find_child_in(seg, "net")) else {
            continue;
        };
        segments_count += 1;
        raw_tracks.push(RawTrack {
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
        let Some(layer_name) = find_child_in(arc, "layer").and_then(|l| l.get(1)?.as_atom()) else {
            continue;
        };
        let Some(&layer) = layer_map.get(layer_name) else {
            continue;
        };
        let Some(net) = net_registry.resolve_expr(find_child_in(arc, "net")) else {
            continue;
        };
        arcs_count += 1;
        let pts = tessellate_arc_mm(start, mid, end, arc_tol);
        for pair in pts.windows(2) {
            raw_tracks.push(RawTrack {
                net,
                layer,
                start: pair[0],
                end: pair[1],
                width_mm: width,
            });
        }
    }

    // Vias: `(via ...)`.
    let mut raw_vias: Vec<RawVia> = Vec::new();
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
        let Some(net) = net_registry.resolve_expr(find_child_in(via, "net")) else {
            continue;
        };
        let (start_layer, end_layer) = parse_via_layers(via, &layer_map, &layers);
        raw_vias.push(RawVia {
            net,
            pos: (vx, vy),
            diameter_mm: size,
            drill_mm: drill,
            start_layer,
            end_layer,
        });
    }

    // Zones: keepout zones & copper pour zones.
    let mut raw_zone_outlines: Vec<RawZoneOutline> = Vec::new();
    let mut raw_filled_zones: Vec<RawFilledZone> = Vec::new();
    let mut copper_zones_count = 0usize;
    let mut filled_polygons_count = 0usize;

    for (zi, zone) in root.children_with_tag("zone").enumerate() {
        if find_child_in(zone, "keepout").is_some() {
            if let Some(ko) = parse_keepout_zone(
                zone,
                format!("KEEPOUT_{}", zi + 1),
                &layer_map,
                layers.len(),
                arc_tol,
            ) {
                raw_keepouts.push(ko);
            }
            continue;
        }

        let Some(zone_layer_set) = parse_zone_layers(zone, &layer_map, layers.len()) else {
            continue;
        };

        // Copper pour or teardrop zone.
        let Some(net) = net_registry.resolve_expr(find_child_in(zone, "net")) else {
            continue;
        };

        let teardrop = is_teardrop_zone(zone);
        let raw_clearance_mm = find_child_in(zone, "connect_pads")
            .and_then(|cp| find_child_in(cp, "clearance"))
            .and_then(|c| c.get(1)?.as_f64());
        let filled_clearance_mm = if teardrop {
            None
        } else {
            raw_clearance_mm.filter(|&c| c > 0.0)
        };
        if !teardrop {
            copper_zones_count += 1;

            let clearance_mm = raw_clearance_mm.unwrap_or(0.2).max(0.0);

            if let Some(poly_expr) = find_child_in(zone, "polygon")
                && let Some(pts_expr) = find_child_in(poly_expr, "pts")
            {
                let pts = parse_pts_mm(pts_expr, arc_tol);
                if pts.len() >= 3 {
                    for l in &layers {
                        if zone_layer_set.contains(l.id) {
                            raw_zone_outlines.push(RawZoneOutline {
                                net,
                                layer: l.id,
                                pts: pts.clone(),
                                clearance_mm,
                            });
                        }
                    }
                }
            }
        }

        // Group filled polygons by layer.
        let mut fills_by_layer: HashMap<LayerId, Vec<Vec<(f64, f64)>>> = HashMap::new();
        for fp in children_in(zone, "filled_polygon") {
            let fill_layer = find_child_in(fp, "layer")
                .and_then(|l| l.get(1)?.as_atom())
                .and_then(|name| layer_map.get(name).copied())
                .or_else(|| match &zone_layer_set {
                    LayerSet::Single(l) => Some(*l),
                    LayerSet::Some(v) => v.first().copied(),
                    LayerSet::All => layers.first().map(|l| l.id),
                });
            let Some(layer) = fill_layer else {
                continue;
            };
            if let Some(pts_expr) = find_child_in(fp, "pts") {
                let pts = parse_pts_mm(pts_expr, arc_tol);
                if pts.len() >= 3 {
                    filled_polygons_count += 1;
                    fills_by_layer.entry(layer).or_default().push(pts);
                }
            }
        }
        for (layer, polys) in fills_by_layer {
            raw_filled_zones.push(RawFilledZone {
                net,
                layer,
                clearance_mm: filled_clearance_mm,
                polys,
            });
        }
    }

    let (mut nets, net_name_map) = net_registry.into_parts();

    // 4. Chain Edge.Cuts segments into closed loops and determine coordinate bounds.
    let mut all_edge_loops = edge_closed_loops_mm;
    let chained = chain_open_segments_mm(&edge_open_segs_mm, 0.05);
    all_edge_loops.extend(chained);

    let (mut min_x, mut min_y, mut max_x, mut max_y) = compute_edge_bounds_mm(&all_edge_loops)
        .unwrap_or_else(|| {
            warnings.push(
                "no closed Edge.Cuts outline found; deriving bounding box from pads/tracks".into(),
            );
            compute_fallback_bounds_mm(&raw_pads, &raw_tracks, &raw_vias)
        });

    let original_origin_mm = (min_x, min_y);

    // Ensure every pad center lies inside the board bounding Rect so `Board::validate()` passes.
    for rp in &raw_pads {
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

    let map_pt = |(kx, ky): (f64, f64)| -> Point {
        Point::new(Nm::from_mm(kx - min_x), Nm::from_mm(max_y - ky))
    };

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
            (r.min.x.0 - outline_rect.min.x.0).abs() <= 2_000
                && (r.min.y.0 - outline_rect.min.y.0).abs() <= 2_000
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

    // 5. Convert pads, keepouts, zones, tracks, and vias to canonical `Nm`.
    let pads: Vec<Pad> = raw_pads
        .into_iter()
        .enumerate()
        .map(|(i, rp)| Pad {
            id: PadId(i as u32 + 1),
            name: rp.name,
            position: map_pt(rp.pos),
            shape: rp.shape,
            rotation_mdeg: rp.rotation_mdeg,
            layers: rp.layers,
            net: rp.net,
            drill: rp.drill,
        })
        .collect();

    let keepouts: Vec<Keepout> = raw_keepouts
        .into_iter()
        .filter_map(|rk| {
            let poly = Polygon::new(rk.pts.into_iter().map(&map_pt).collect());
            let rect = poly.bbox()?;
            let polygon = if poly.is_axis_aligned_rect(2_000).is_some() {
                None
            } else {
                Some(poly)
            };
            Some(Keepout {
                name: rk.name,
                rect,
                polygon,
                layers: rk.layers,
            })
        })
        .collect();

    let zones: Vec<ZoneOutline> = raw_zone_outlines
        .into_iter()
        .map(|rz| ZoneOutline {
            net: rz.net,
            layer: rz.layer,
            outline: Polygon::new(rz.pts.into_iter().map(&map_pt).collect()),
            clearance: Nm::from_mm(rz.clearance_mm),
        })
        .collect();

    let tracks: Vec<Track> = raw_tracks
        .iter()
        .map(|rt| Track {
            net: rt.net,
            layer: rt.layer,
            start: map_pt(rt.start),
            end: map_pt(rt.end),
            width: Nm::from_mm(rt.width_mm),
        })
        .collect();

    let vias: Vec<Via> = raw_vias
        .iter()
        .map(|rv| Via {
            net: rv.net,
            position: map_pt(rv.pos),
            diameter: Nm::from_mm(rv.diameter_mm),
            drill: Nm::from_mm(rv.drill_mm),
            start_layer: rv.start_layer,
            end_layer: rv.end_layer,
        })
        .collect();

    let filled_zones: Vec<FilledZone> = raw_filled_zones
        .into_iter()
        .map(|fz| FilledZone {
            net: fz.net,
            layer: fz.layer,
            clearance: fz.clearance_mm.map(Nm::from_mm).filter(|&c| c > Nm::ZERO),
            polygons: fz
                .polys
                .into_iter()
                .map(|pts| Polygon::new(pts.into_iter().map(&map_pt).collect()))
                .filter(Polygon::is_valid)
                .collect(),
        })
        .collect();

    // 6. Determine design rules (override > .kicad_pro > .kicad_pcb setup > inferred > default).
    let (rules, rule_source) = resolve_design_rules(
        &root,
        kicad_pro_json,
        &options.rules_override,
        &layers,
        &tracks,
        &vias,
        &mut nets,
        &net_name_map,
        &mut warnings,
    );

    let board_name = options
        .name
        .clone()
        .unwrap_or_else(|| "kicad_board".to_string());

    let board = Board {
        name: board_name,
        outline: outline_rect,
        outline_polygon,
        cutouts,
        layers,
        nets,
        pads,
        keepouts,
        zones,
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
        warnings.push(format!(
            "{outside_count} pad(s) lie outside the Edge.Cuts substrate (e.g. {})",
            outside_samples.join(", ")
        ));
    }

    let reference = RoutingSolution {
        tracks,
        vias,
        zones: filled_zones,
    };

    let metadata = KicadMetadata {
        format_version,
        generator,
        rule_source,
        footprints_count,
        segments_count,
        arcs_count,
        vias_count: reference.vias.len(),
        copper_zones_count,
        filled_polygons_count,
        keepouts_count: board.keepouts.len(),
        edge_cuts_loops,
        original_origin_mm,
    };

    Ok(LoadedKicadBoard {
        board,
        reference,
        metadata,
        warnings,
    })
}

struct NetRegistry<'a> {
    ignored: HashSet<&'a str>,
    nets: Vec<Net>,
    id_map: HashMap<u32, NetId>,
    name_map: HashMap<String, NetId>,
}

impl<'a> NetRegistry<'a> {
    fn new(ignore_nets: &'a [String]) -> Self {
        Self {
            ignored: ignore_nets.iter().map(String::as_str).collect(),
            nets: Vec::new(),
            id_map: HashMap::new(),
            name_map: HashMap::new(),
        }
    }

    fn register_declared(&mut self, k_num: u32, name: &str) {
        if k_num == 0 || name.is_empty() || self.ignored.contains(name) {
            return;
        }
        if let Some(id) = self.intern_name(name) {
            self.id_map.insert(k_num, id);
        }
    }

    fn intern_name(&mut self, name: &str) -> Option<NetId> {
        if name.is_empty() || self.ignored.contains(name) {
            return None;
        }
        if let Some(&id) = self.name_map.get(name) {
            return Some(id);
        }
        let id = NetId(self.nets.len() as u32 + 1);
        self.nets.push(Net::new(id, name.to_string()));
        self.name_map.insert(name.to_string(), id);
        Some(id)
    }

    /// Resolve a `(net ...)` node from either KiCad 6-9 (`(net <u32>)` / `(net <u32> "<name>")`)
    /// or KiCad 10 (`(net "<name>")`).
    fn resolve_expr(&mut self, net_expr: Option<&[SExpr]>) -> Option<NetId> {
        let expr = net_expr?;
        let first = expr.get(1)?;
        if let Some(k_num) = first.as_u32() {
            if k_num == 0 {
                return None;
            }
            if let Some(&id) = self.id_map.get(&k_num) {
                return Some(id);
            }
            if let Some(name) = expr.get(2).and_then(SExpr::as_atom)
                && let Some(id) = self.intern_name(name)
            {
                self.id_map.insert(k_num, id);
                return Some(id);
            }
            return None;
        }
        let name = first.as_atom()?;
        self.intern_name(name)
    }

    fn into_parts(self) -> (Vec<Net>, HashMap<String, NetId>) {
        (self.nets, self.name_map)
    }
}

fn is_teardrop_zone(zone: &[SExpr]) -> bool {
    find_child_in(zone, "attr")
        .and_then(|attr| find_child_in(attr, "teardrop"))
        .is_some()
}

fn parse_keepout_zone(
    zone: &[SExpr],
    fallback_name: String,
    layer_map: &HashMap<String, LayerId>,
    total_layers: usize,
    arc_tol: f64,
) -> Option<RawKeepout> {
    let ko = find_child_in(zone, "keepout")?;
    let zone_layer_set = parse_zone_layers(zone, layer_map, total_layers)?;
    let blocks_tracks =
        find_child_in(ko, "tracks").and_then(|v| v.get(1)?.as_atom()) == Some("not_allowed");
    let blocks_vias =
        find_child_in(ko, "vias").and_then(|v| v.get(1)?.as_atom()) == Some("not_allowed");
    if !(blocks_tracks || blocks_vias) {
        return None;
    }
    let poly_expr = find_child_in(zone, "polygon")?;
    let pts_expr = find_child_in(poly_expr, "pts")?;
    let pts = parse_pts_mm(pts_expr, arc_tol);
    if pts.len() < 3 {
        return None;
    }
    let name = find_child_in(zone, "name")
        .and_then(|n| n.get(1)?.as_atom())
        .filter(|s| !s.is_empty())
        .map(ToOwned::to_owned)
        .unwrap_or(fallback_name);
    Some(RawKeepout {
        name,
        pts,
        layers: zone_layer_set,
    })
}

struct RawPad {
    name: String,
    pos: (f64, f64),
    shape: PadShape,
    rotation_mdeg: i32,
    layers: LayerSet,
    net: Option<NetId>,
    drill: Option<Nm>,
}

struct RawTrack {
    net: NetId,
    layer: LayerId,
    start: (f64, f64),
    end: (f64, f64),
    width_mm: f64,
}

struct RawVia {
    net: NetId,
    pos: (f64, f64),
    diameter_mm: f64,
    drill_mm: f64,
    start_layer: LayerId,
    end_layer: LayerId,
}

struct RawKeepout {
    name: String,
    pts: Vec<(f64, f64)>,
    layers: LayerSet,
}

struct RawZoneOutline {
    net: NetId,
    layer: LayerId,
    pts: Vec<(f64, f64)>,
    clearance_mm: f64,
}

struct RawFilledZone {
    net: NetId,
    layer: LayerId,
    clearance_mm: Option<f64>,
    polys: Vec<Vec<(f64, f64)>>,
}

fn parse_copper_layers(
    root: &SExpr,
    warnings: &mut Vec<String>,
) -> (Vec<Layer>, HashMap<String, LayerId>) {
    let mut raw_copper: Vec<(u32, String)> = Vec::new();
    if let Some(layers_expr) = root.find_child("layers") {
        for item in layers_expr.iter().skip(1) {
            let Some(entry) = item.as_list() else {
                continue;
            };
            let Some(k_id) = entry.first().and_then(SExpr::as_u32) else {
                continue;
            };
            let Some(name) = entry.get(1).and_then(SExpr::as_atom) else {
                continue;
            };
            let layer_type = entry.get(2).and_then(SExpr::as_atom).unwrap_or("");
            let is_copper = name.ends_with(".Cu")
                || matches!(layer_type, "signal" | "power" | "mixed" | "jumper");
            if is_copper {
                raw_copper.push((k_id, name.to_string()));
            }
        }
    }

    if raw_copper.is_empty() {
        warnings.push("no copper layers found in (layers ...); defaulting to F.Cu/B.Cu".into());
        raw_copper.push((0, "F.Cu".into()));
        raw_copper.push((31, "B.Cu".into()));
    }

    // Order canonically: F.Cu first, then inner layers sorted by KiCad layer id, then B.Cu last.
    raw_copper.sort_by_key(|(k_id, name)| {
        let rank = if name == "F.Cu" {
            0u8
        } else if name == "B.Cu" {
            2u8
        } else {
            1u8
        };
        (rank, *k_id)
    });

    let mut layers = Vec::with_capacity(raw_copper.len());
    let mut map = HashMap::new();
    for (idx, (_, name)) in raw_copper.into_iter().enumerate() {
        let lid = LayerId(idx as u8);
        map.insert(name.clone(), lid);
        layers.push(Layer::new(lid, name));
    }
    (layers, map)
}

fn parse_layer_names_to_set(
    names: &[&str],
    layer_map: &HashMap<String, LayerId>,
    total_layers: usize,
) -> Option<LayerSet> {
    let mut matched: Vec<LayerId> = Vec::new();
    for &name in names {
        if name == "*.Cu" {
            return Some(LayerSet::All);
        }
        if name == "F&B.Cu" {
            if let Some(&f) = layer_map.get("F.Cu") {
                matched.push(f);
            }
            if let Some(&b) = layer_map.get("B.Cu") {
                matched.push(b);
            }
            continue;
        }
        if let Some(&lid) = layer_map.get(name) {
            matched.push(lid);
        }
    }
    matched.sort_unstable();
    matched.dedup();
    if matched.is_empty() {
        None
    } else if matched.len() == total_layers {
        Some(LayerSet::All)
    } else if matched.len() == 1 {
        Some(LayerSet::Single(matched[0]))
    } else {
        Some(LayerSet::Some(matched))
    }
}

fn parse_zone_layers(
    zone: &[SExpr],
    layer_map: &HashMap<String, LayerId>,
    total_layers: usize,
) -> Option<LayerSet> {
    if let Some(layers_expr) = find_child_in(zone, "layers") {
        let names: Vec<&str> = layers_expr
            .iter()
            .skip(1)
            .filter_map(SExpr::as_atom)
            .collect();
        return parse_layer_names_to_set(&names, layer_map, total_layers);
    }
    if let Some(layer_expr) = find_child_in(zone, "layer")
        && let Some(name) = layer_expr.get(1).and_then(SExpr::as_atom)
    {
        return parse_layer_names_to_set(&[name], layer_map, total_layers);
    }
    None
}

fn parse_via_layers(
    via: &[SExpr],
    layer_map: &HashMap<String, LayerId>,
    layers: &[Layer],
) -> (LayerId, LayerId) {
    let default_lo = layers.first().map(|l| l.id).unwrap_or(LayerId::TOP);
    let default_hi = layers.last().map(|l| l.id).unwrap_or(default_lo);
    if let Some(layers_expr) = find_child_in(via, "layers") {
        let l1 = layers_expr
            .get(1)
            .and_then(SExpr::as_atom)
            .and_then(|s| layer_map.get(s).copied());
        let l2 = layers_expr
            .get(2)
            .and_then(SExpr::as_atom)
            .and_then(|s| layer_map.get(s).copied());
        if let (Some(a), Some(b)) = (l1, l2) {
            return (a.min(b), a.max(b));
        }
    }
    (default_lo, default_hi)
}

fn extract_footprint_ref(fp: &[SExpr], index: usize) -> String {
    // KiCad 8/9: `(property "Reference" "U1" ...)`
    for prop in children_in(fp, "property") {
        if prop.get(1).and_then(SExpr::as_atom) == Some("Reference")
            && let Some(val) = prop.get(2).and_then(SExpr::as_atom)
            && !val.is_empty()
        {
            return val.to_string();
        }
    }
    // KiCad 6/7: `(fp_text reference "U1" ...)`
    for txt in children_in(fp, "fp_text") {
        if txt.get(1).and_then(SExpr::as_atom) == Some("reference")
            && let Some(val) = txt.get(2).and_then(SExpr::as_atom)
            && !val.is_empty()
        {
            return val.to_string();
        }
    }
    format!("FP{index}")
}

fn parse_xy(expr: Option<&[SExpr]>) -> Option<(f64, f64)> {
    let list = expr?;
    let x = list.get(1)?.as_f64()?;
    let y = list.get(2)?.as_f64()?;
    Some((x, y))
}

fn parse_at_opt_rot(expr: Option<&[SExpr]>) -> Option<(f64, f64, f64)> {
    let list = expr?;
    let x = list.get(1)?.as_f64()?;
    let y = list.get(2)?.as_f64()?;
    let rot = list.get(3).and_then(SExpr::as_f64).unwrap_or(0.0);
    Some((x, y, rot))
}

/// Transform a footprint-local point `(lx, ly)` into KiCad board coordinates (+Y down,
/// `frot_deg` CCW on screen).
fn transform_fp_point(fx: f64, fy: f64, frot_deg: f64, lx: f64, ly: f64) -> (f64, f64) {
    if frot_deg.abs() < 1e-9 {
        return (fx + lx, fy + ly);
    }
    let rad = frot_deg.to_radians();
    let c = rad.cos();
    let s = rad.sin();
    (fx + lx * c + ly * s, fy - lx * s + ly * c)
}

fn parse_raw_pad(
    pad: &[SExpr],
    refdes: &str,
    fp_pose: (f64, f64, f64),
    layer_map: &HashMap<String, LayerId>,
    total_layers: usize,
    net_registry: &mut NetRegistry<'_>,
    warnings: &mut Vec<String>,
) -> Option<RawPad> {
    let pad_num = pad.get(1).and_then(SExpr::as_atom).unwrap_or("");
    let pad_type = pad.get(2).and_then(SExpr::as_atom).unwrap_or("smd");
    let shape_str = pad.get(3).and_then(SExpr::as_atom).unwrap_or("rect");

    let (lx, ly, abs_rot_deg) = parse_at_opt_rot(find_child_in(pad, "at"))?;
    let (fx, fy, frot) = fp_pose;
    let pos = transform_fp_point(fx, fy, frot, lx, ly);
    let rotation_mdeg = ((abs_rot_deg * 1000.0).round() as i32).rem_euclid(360_000);

    let (w_mm, h_mm) = parse_xy(find_child_in(pad, "size"))?;
    let drill_mm = parse_pad_drill_mm(find_child_in(pad, "drill"));

    let layers_names: Vec<&str> = find_child_in(pad, "layers")
        .map(|l| l.iter().skip(1).filter_map(SExpr::as_atom).collect())
        .unwrap_or_default();

    // Non-plated through-holes (mounting holes) have no copper, but their drill hole
    // still acts as an all-layer mechanical obstacle.
    if pad_type == "np_thru_hole" {
        let d_mm = drill_mm.unwrap_or(w_mm.max(h_mm));
        if d_mm <= 0.0 {
            return None;
        }
        let d = Nm::from_mm(d_mm);
        let name = if pad_num.is_empty() {
            format!("{refdes}.NPTH")
        } else {
            format!("{refdes}.{pad_num}")
        };
        return Some(RawPad {
            name,
            pos,
            shape: PadShape::Circle { diameter: d },
            rotation_mdeg: 0,
            layers: LayerSet::All,
            net: None,
            drill: Some(d),
        });
    }

    let layers = parse_layer_names_to_set(&layers_names, layer_map, total_layers)?;

    let net = net_registry.resolve_expr(find_child_in(pad, "net"));

    let shape = match shape_str {
        "circle" => PadShape::Circle {
            diameter: Nm::from_mm(w_mm.max(h_mm)),
        },
        "rect" => PadShape::Rect {
            width: Nm::from_mm(w_mm),
            height: Nm::from_mm(h_mm),
        },
        "oval" => {
            if (w_mm - h_mm).abs() < 1e-6 {
                PadShape::Circle {
                    diameter: Nm::from_mm(w_mm),
                }
            } else {
                PadShape::Oval {
                    width: Nm::from_mm(w_mm),
                    height: Nm::from_mm(h_mm),
                }
            }
        }
        "roundrect" => {
            let width = Nm::from_mm(w_mm);
            let height = Nm::from_mm(h_mm);
            let rratio = find_child_in(pad, "roundrect_rratio")
                .and_then(|r| r.get(1)?.as_f64())
                .unwrap_or(0.25)
                .clamp(0.0, 0.5);
            let corner_mm = w_mm.min(h_mm) * rratio;
            if corner_mm <= 1e-6 {
                PadShape::Rect { width, height }
            } else {
                let max_radius = Nm(width.min(height).0 / 2);
                PadShape::RoundRect {
                    width,
                    height,
                    corner_radius: Nm::from_mm(corner_mm).min(max_radius),
                }
            }
        }
        other => {
            if other == "custom" || other == "trapezoid" {
                let msg = format!("approximated '{other}' pad {refdes}.{pad_num} as bounding rect");
                if warnings.len() < 16 {
                    warnings.push(msg);
                }
            }
            PadShape::Rect {
                width: Nm::from_mm(w_mm),
                height: Nm::from_mm(h_mm),
            }
        }
    };

    let drill = if pad_type == "thru_hole" {
        drill_mm.filter(|&d| d > 0.0).map(Nm::from_mm)
    } else {
        None
    };

    let name = if pad_num.is_empty() {
        refdes.to_string()
    } else {
        format!("{refdes}.{pad_num}")
    };

    Some(RawPad {
        name,
        pos,
        shape,
        rotation_mdeg,
        layers,
        net,
        drill,
    })
}

fn parse_pad_drill_mm(drill_expr: Option<&[SExpr]>) -> Option<f64> {
    let list = drill_expr?;
    let first = list.get(1)?;
    if first.as_atom() == Some("oval") {
        let a = list.get(2).and_then(SExpr::as_f64)?;
        let b = list.get(3).and_then(SExpr::as_f64).unwrap_or(a);
        Some(a.max(b))
    } else {
        first.as_f64()
    }
}

type PtMm = (f64, f64);
type SegMm = (PtMm, PtMm);

fn collect_graphic_edge_cuts(
    root: &SExpr,
    prefix: &str,
    fp_pose: Option<(f64, f64, f64)>,
    arc_tol: f64,
    closed_loops: &mut Vec<Vec<PtMm>>,
    open_segs: &mut Vec<SegMm>,
) {
    if let Some(items) = root.as_list() {
        collect_graphic_edge_cuts_slice(items, prefix, fp_pose, arc_tol, closed_loops, open_segs);
    }
}

fn collect_graphic_edge_cuts_slice(
    items: &[SExpr],
    prefix: &str,
    fp_pose: Option<(f64, f64, f64)>,
    arc_tol: f64,
    closed_loops: &mut Vec<Vec<PtMm>>,
    open_segs: &mut Vec<SegMm>,
) {
    let xform = |pt: (f64, f64)| -> (f64, f64) {
        if let Some((fx, fy, frot)) = fp_pose {
            transform_fp_point(fx, fy, frot, pt.0, pt.1)
        } else {
            pt
        }
    };

    let is_edge_cuts = |node: &[SExpr]| -> bool {
        find_child_in(node, "layer").and_then(|l| l.get(1)?.as_atom()) == Some("Edge.Cuts")
    };

    let line_tag = format!("{prefix}line");
    for line in children_in(items, &line_tag) {
        if !is_edge_cuts(line) {
            continue;
        }
        if let (Some(a), Some(b)) = (
            parse_xy(find_child_in(line, "start")),
            parse_xy(find_child_in(line, "end")),
        ) {
            open_segs.push((xform(a), xform(b)));
        }
    }

    let arc_tag = format!("{prefix}arc");
    for arc in children_in(items, &arc_tag) {
        if !is_edge_cuts(arc) {
            continue;
        }
        if let (Some(a), Some(m), Some(b)) = (
            parse_xy(find_child_in(arc, "start")),
            parse_xy(find_child_in(arc, "mid")),
            parse_xy(find_child_in(arc, "end")),
        ) {
            let pts = tessellate_arc_mm(xform(a), xform(m), xform(b), arc_tol);
            for w in pts.windows(2) {
                open_segs.push((w[0], w[1]));
            }
        }
    }

    let rect_tag = format!("{prefix}rect");
    for rect in children_in(items, &rect_tag) {
        if !is_edge_cuts(rect) {
            continue;
        }
        if let (Some((x1, y1)), Some((x2, y2))) = (
            parse_xy(find_child_in(rect, "start")),
            parse_xy(find_child_in(rect, "end")),
        ) {
            closed_loops.push(vec![
                xform((x1, y1)),
                xform((x2, y1)),
                xform((x2, y2)),
                xform((x1, y2)),
            ]);
        }
    }

    let circle_tag = format!("{prefix}circle");
    for circ in children_in(items, &circle_tag) {
        if !is_edge_cuts(circ) {
            continue;
        }
        if let (Some(c), Some(e)) = (
            parse_xy(find_child_in(circ, "center")),
            parse_xy(find_child_in(circ, "end")),
        ) {
            let tc = xform(c);
            let te = xform(e);
            let r = (te.0 - tc.0).hypot(te.1 - tc.1);
            if r > 1e-4 {
                let steps = ((std::f64::consts::PI / (1.0 - (arc_tol / r).min(0.5)).acos()).ceil()
                    as usize)
                    .clamp(16, 72);
                let mut loop_pts = Vec::with_capacity(steps);
                for i in 0..steps {
                    let ang = (i as f64 / steps as f64) * std::f64::consts::TAU;
                    loop_pts.push((tc.0 + r * ang.cos(), tc.1 + r * ang.sin()));
                }
                closed_loops.push(loop_pts);
            }
        }
    }

    let poly_tag = format!("{prefix}poly");
    for poly in children_in(items, &poly_tag) {
        if !is_edge_cuts(poly) {
            continue;
        }
        if let Some(pts_expr) = find_child_in(poly, "pts") {
            let pts: Vec<(f64, f64)> = parse_pts_mm(pts_expr, arc_tol)
                .into_iter()
                .map(xform)
                .collect();
            if pts.len() >= 3 {
                closed_loops.push(pts);
            }
        }
    }
}

/// Parse a KiCad `(pts (xy x y) ... (arc (start ...) (mid ...) (end ...)) ...)` list.
fn parse_pts_mm(pts_expr: &[SExpr], arc_tol: f64) -> Vec<(f64, f64)> {
    let mut out = Vec::new();
    for item in pts_expr.iter().skip(1) {
        match item.tag() {
            Some("xy") => {
                if let Some(pt) = parse_xy(item.as_list()) {
                    push_dedup_mm(&mut out, pt);
                }
            }
            Some("arc") => {
                if let Some(arc_list) = item.as_list()
                    && let (Some(a), Some(m), Some(b)) = (
                        parse_xy(find_child_in(arc_list, "start")),
                        parse_xy(find_child_in(arc_list, "mid")),
                        parse_xy(find_child_in(arc_list, "end")),
                    )
                {
                    for pt in tessellate_arc_mm(a, m, b, arc_tol) {
                        push_dedup_mm(&mut out, pt);
                    }
                }
            }
            _ => {}
        }
    }
    out
}

fn push_dedup_mm(pts: &mut Vec<(f64, f64)>, pt: (f64, f64)) {
    if let Some(&last) = pts.last()
        && (last.0 - pt.0).hypot(last.1 - pt.1) < 1e-5
    {
        return;
    }
    pts.push(pt);
}

/// Tessellate a 3-point circular arc `(start, mid, end)` into a polyline with sagitta
/// error at most `tol_mm`.
pub fn tessellate_arc_mm(
    start: (f64, f64),
    mid: (f64, f64),
    end: (f64, f64),
    tol_mm: f64,
) -> Vec<(f64, f64)> {
    let (x1, y1) = start;
    let (xm, ym) = mid;
    let (x2, y2) = end;

    let d = 2.0 * (x1 * (ym - y2) + xm * (y2 - y1) + x2 * (y1 - ym));
    if d.abs() < 1e-10 {
        return vec![start, mid, end];
    }

    let s1 = x1 * x1 + y1 * y1;
    let sm = xm * xm + ym * ym;
    let s2 = x2 * x2 + y2 * y2;
    let cx = (s1 * (ym - y2) + sm * (y2 - y1) + s2 * (y1 - ym)) / d;
    let cy = (s1 * (x2 - xm) + sm * (x1 - x2) + s2 * (xm - x1)) / d;
    let r = (x1 - cx).hypot(y1 - cy);
    if !r.is_finite() || r > 1e5 || r < 1e-6 {
        return vec![start, mid, end];
    }

    let tau = std::f64::consts::TAU;
    let a_start = (y1 - cy).atan2(x1 - cx);
    let a_mid = (ym - cy).atan2(xm - cx);
    let a_end = (y2 - cy).atan2(x2 - cx);

    let dm = (a_mid - a_start).rem_euclid(tau);
    let de = (a_end - a_start).rem_euclid(tau);
    let sweep = if dm < de { de } else { -(tau - de) };

    let max_step_ang = if tol_mm < r {
        2.0 * (1.0 - tol_mm / r).clamp(-1.0, 1.0).acos()
    } else {
        std::f64::consts::FRAC_PI_4
    };
    let steps = ((sweep.abs() / max_step_ang.max(1e-3)).ceil() as usize).clamp(4, 64);

    let mut pts = Vec::with_capacity(steps + 1);
    pts.push(start);
    for i in 1..steps {
        let ang = a_start + sweep * (i as f64 / steps as f64);
        pts.push((cx + r * ang.cos(), cy + r * ang.sin()));
    }
    pts.push(end);
    pts
}

/// Chain open `Edge.Cuts` segments into closed polygon loops by endpoint proximity.
fn chain_open_segments_mm(segs: &[SegMm], tol_mm: f64) -> Vec<Vec<PtMm>> {
    let mut used = vec![false; segs.len()];
    let mut loops = Vec::new();

    for i in 0..segs.len() {
        if used[i] {
            continue;
        }
        used[i] = true;
        let mut chain = vec![segs[i].0, segs[i].1];

        loop {
            let head = chain[0];
            let tail = *chain.last().unwrap();
            if chain.len() >= 4 && (head.0 - tail.0).hypot(head.1 - tail.1) <= tol_mm {
                chain.pop();
                loops.push(chain);
                break;
            }

            // Find closest unused segment endpoint to `tail`.
            let mut best: Option<(usize, bool, f64)> = None;
            for (j, &(a, b)) in segs.iter().enumerate() {
                if used[j] {
                    continue;
                }
                let da = (tail.0 - a.0).hypot(tail.1 - a.1);
                if da <= tol_mm && best.is_none_or(|(_, _, bd)| da < bd) {
                    best = Some((j, false, da));
                }
                let db = (tail.0 - b.0).hypot(tail.1 - b.1);
                if db <= tol_mm && best.is_none_or(|(_, _, bd)| db < bd) {
                    best = Some((j, true, db));
                }
            }

            if let Some((j, rev, _)) = best {
                used[j] = true;
                let next_pt = if rev { segs[j].0 } else { segs[j].1 };
                push_dedup_mm(&mut chain, next_pt);
            } else {
                // Close open chain if it ended near head anyway.
                if chain.len() >= 3 && (head.0 - tail.0).hypot(head.1 - tail.1) <= tol_mm * 4.0 {
                    loops.push(chain);
                }
                break;
            }
        }
    }

    loops
}

fn compute_edge_bounds_mm(loops: &[Vec<(f64, f64)>]) -> Option<(f64, f64, f64, f64)> {
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    let mut any = false;
    for l in loops {
        for &(x, y) in l {
            any = true;
            min_x = min_x.min(x);
            min_y = min_y.min(y);
            max_x = max_x.max(x);
            max_y = max_y.max(y);
        }
    }
    any.then_some((min_x, min_y, max_x, max_y))
}

fn compute_fallback_bounds_mm(
    pads: &[RawPad],
    tracks: &[RawTrack],
    vias: &[RawVia],
) -> (f64, f64, f64, f64) {
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;

    let mut include = |(x, y): (f64, f64)| {
        min_x = min_x.min(x);
        min_y = min_y.min(y);
        max_x = max_x.max(x);
        max_y = max_y.max(y);
    };

    for p in pads {
        include(p.pos);
    }
    for t in tracks {
        include(t.start);
        include(t.end);
    }
    for v in vias {
        include(v.pos);
    }

    if !min_x.is_finite() {
        return (0.0, 0.0, 20.0, 20.0);
    }
    (min_x - 2.0, min_y - 2.0, max_x + 2.0, max_y + 2.0)
}

#[expect(clippy::too_many_arguments)]
fn resolve_design_rules(
    root: &SExpr,
    kicad_pro_json: Option<&str>,
    overrides: &DesignRulesOverride,
    layers: &[Layer],
    tracks: &[Track],
    vias: &[Via],
    nets: &mut [Net],
    net_name_map: &HashMap<String, NetId>,
    warnings: &mut Vec<String>,
) -> (DesignRules, RuleSource) {
    let mut rules = DesignRules::default();
    let mut source = RuleSource::Default;
    let mut setup_set_blind_buried = false;

    // 1. Legacy .kicad_pcb `(setup ...)` block.
    if let Some(setup) = root.find_child("setup") {
        let mut found_any = false;
        if let Some(v) = find_child_in(setup, "trace_min").and_then(|x| x.get(1)?.as_f64())
            && v > 0.0
        {
            rules.trace_width = Nm::from_mm(v);
            found_any = true;
        }
        if let Some(v) = find_child_in(setup, "via_min_size").and_then(|x| x.get(1)?.as_f64())
            && v > 0.0
        {
            rules.via_diameter = Nm::from_mm(v);
            found_any = true;
        }
        if let Some(v) = find_child_in(setup, "via_min_drill").and_then(|x| x.get(1)?.as_f64())
            && v > 0.0
        {
            rules.via_drill = Nm::from_mm(v);
            found_any = true;
        }
        if let Some(flag) =
            find_child_in(setup, "blind_buried_vias_allowed").and_then(|x| x.get(1)?.as_atom())
        {
            match flag {
                "yes" => {
                    rules.allow_blind_buried_vias = true;
                    found_any = true;
                    setup_set_blind_buried = true;
                }
                "no" => {
                    rules.allow_blind_buried_vias = false;
                    found_any = true;
                    setup_set_blind_buried = true;
                }
                _ => {}
            }
        }
        if found_any {
            source = RuleSource::KicadPcbSetup;
        }
    }

    // 2. Sibling `.kicad_pro` JSON rules & netclasses (KiCad 6-10 canonical location).
    if let Some(pro_str) = kicad_pro_json {
        match parse_json(pro_str) {
            Ok(json) => {
                if apply_kicad_pro_rules(&json, &mut rules, nets, net_name_map) {
                    source = RuleSource::KicadPro;
                }
            }
            Err(err) => warnings.push(format!("failed to parse sibling .kicad_pro: {err}")),
        }
    }

    // 3. If no .kicad_pro rules were found, infer conservative minimums from observed reference
    //    copper so a board routed at 0.15mm/0.45mm doesn't fail 0.25mm/0.60mm defaults.
    if source == RuleSource::Default || source == RuleSource::KicadPcbSetup {
        let mut inferred = false;
        if let Some(min_w) = tracks
            .iter()
            .map(|t| t.width)
            .filter(|w| w.0 > 20_000)
            .min()
            && min_w < rules.trace_width
        {
            rules.trace_width = min_w;
            // Tight-trace boards typically use matching clearance <= trace width.
            if rules.clearance > min_w {
                rules.clearance = min_w;
            }
            inferred = true;
        }
        if let Some(min_vd) = vias
            .iter()
            .map(|v| v.diameter)
            .filter(|d| d.0 > 50_000)
            .min()
            && min_vd < rules.via_diameter
        {
            rules.via_diameter = min_vd;
            inferred = true;
        }
        if let Some(min_vdr) = vias.iter().map(|v| v.drill).filter(|d| d.0 > 20_000).min()
            && min_vdr < rules.via_drill
        {
            rules.via_drill = min_vdr;
            inferred = true;
        }
        if !setup_set_blind_buried
            && !rules.allow_blind_buried_vias
            && let (Some(top), Some(bottom)) =
                (layers.first().map(|l| l.id), layers.last().map(|l| l.id))
            && vias.iter().any(|v| !v.is_through(top, bottom))
        {
            rules.allow_blind_buried_vias = true;
            inferred = true;
        }
        if inferred {
            source = RuleSource::InferredFromCopper;
        }
    }

    // 4. Explicit user overrides (e.g., from manifest.json).
    let mut has_override = false;
    if let Some(w) = overrides.trace_width {
        rules.trace_width = w;
        has_override = true;
    }
    if let Some(c) = overrides.clearance {
        rules.clearance = c;
        has_override = true;
    }
    if let Some(vd) = overrides.via_diameter {
        rules.via_diameter = vd;
        has_override = true;
    }
    if let Some(vdr) = overrides.via_drill {
        rules.via_drill = vdr;
        has_override = true;
    }
    if let Some(ec) = overrides.edge_clearance {
        rules.edge_clearance = ec;
        has_override = true;
    }
    if let Some(vip) = overrides.allow_via_in_pad {
        rules.allow_via_in_pad = vip;
        has_override = true;
    }
    if let Some(abb) = overrides.allow_blind_buried_vias {
        rules.allow_blind_buried_vias = abb;
        has_override = true;
    }
    if has_override {
        source = RuleSource::Override;
    }

    // Keep via drill strictly smaller than via diameter so Board::validate() always passes.
    if rules.via_drill >= rules.via_diameter {
        rules.via_drill = Nm((rules.via_diameter.0 / 2).max(10_000));
    }

    (rules, source)
}

fn apply_kicad_pro_rules(
    json: &JsonValue,
    rules: &mut DesignRules,
    nets: &mut [Net],
    net_name_map: &HashMap<String, NetId>,
) -> bool {
    let mut applied = false;

    if let Some(dr) = json.get_path(&["board", "design_settings", "rules"]) {
        if let Some(v) = dr.get("min_track_width").and_then(JsonValue::as_f64)
            && v > 0.0
        {
            rules.trace_width = Nm::from_mm(v);
            applied = true;
        }
        if let Some(v) = dr.get("min_clearance").and_then(JsonValue::as_f64)
            && v >= 0.0
        {
            rules.clearance = Nm::from_mm(v);
            applied = true;
        }
        if let Some(v) = dr.get("min_via_diameter").and_then(JsonValue::as_f64)
            && v > 0.0
        {
            rules.via_diameter = Nm::from_mm(v);
            applied = true;
        }
        if let Some(v) = dr
            .get("min_through_hole_diameter")
            .and_then(JsonValue::as_f64)
            && v > 0.0
        {
            rules.via_drill = Nm::from_mm(v);
            applied = true;
        }
        if let Some(v) = dr
            .get("min_copper_edge_clearance")
            .and_then(JsonValue::as_f64)
            && v >= 0.0
        {
            rules.edge_clearance = Nm::from_mm(v);
            applied = true;
        }
        if let Some(allow) = dr
            .get("allow_blind_buried_vias")
            .and_then(JsonValue::as_bool)
        {
            rules.allow_blind_buried_vias = allow;
            applied = true;
        } else {
            let allow_blind = dr.get("allow_blind_vias").and_then(JsonValue::as_bool);
            let allow_buried = dr.get("allow_buried_vias").and_then(JsonValue::as_bool);
            if allow_blind.is_some() || allow_buried.is_some() {
                rules.allow_blind_buried_vias =
                    allow_blind.unwrap_or(false) || allow_buried.unwrap_or(false);
                applied = true;
            }
        }
    }

    // Read netclasses (`Default` + named classes).
    let mut class_rules: HashMap<String, (Option<Nm>, Option<Nm>)> = HashMap::new();
    if let Some(classes) = json
        .get_path(&["net_settings", "classes"])
        .and_then(JsonValue::as_array)
    {
        for cls in classes {
            let Some(name) = cls.get("name").and_then(JsonValue::as_str) else {
                continue;
            };
            let tw = cls
                .get("track_width")
                .and_then(JsonValue::as_f64)
                .filter(|&v| v > 0.0)
                .map(Nm::from_mm);
            let clr = cls
                .get("clearance")
                .and_then(JsonValue::as_f64)
                .filter(|&v| v >= 0.0)
                .map(Nm::from_mm);
            let vd = cls
                .get("via_diameter")
                .and_then(JsonValue::as_f64)
                .filter(|&v| v > 0.0)
                .map(Nm::from_mm);
            let vdr = cls
                .get("via_drill")
                .and_then(JsonValue::as_f64)
                .filter(|&v| v > 0.0)
                .map(Nm::from_mm);

            if name == "Default" {
                if let Some(w) = tw {
                    rules.trace_width = rules.trace_width.min(w);
                    applied = true;
                }
                if let Some(c) = clr {
                    rules.clearance = rules.clearance.min(c);
                    applied = true;
                }
                if let Some(d) = vd {
                    rules.via_diameter = rules.via_diameter.min(d);
                    applied = true;
                }
                if let Some(dr) = vdr {
                    rules.via_drill = rules.via_drill.min(dr);
                    applied = true;
                }
            } else {
                class_rules.insert(name.to_string(), (tw, clr));
            }
        }
    }

    // Apply per-netclass assignments if present (`net_settings.netclass_assignments`).
    if let Some(assignments) = json
        .get_path(&["net_settings", "netclass_assignments"])
        .and_then(JsonValue::as_object)
    {
        for (net_name, class_val) in assignments {
            let class_name = class_val.as_str().or_else(|| {
                class_val
                    .as_array()
                    .and_then(|arr| arr.first())
                    .and_then(JsonValue::as_str)
            });
            if let Some(cname) = class_name
                && let Some(&(tw, clr)) = class_rules.get(cname)
                && let Some(&nid) = net_name_map.get(net_name)
                && let Some(net) = nets.iter_mut().find(|n| n.id == nid)
            {
                net.trace_width = tw;
                net.clearance = clr;
            }
        }
    }

    applied
}

#[cfg(test)]
mod tests {
    use super::*;
    use pcb_drc::check_drc;

    const SAMPLE_KICAD_8: &str = r#"(kicad_pcb
      (version 20240108)
      (generator "pcbnew")
      (layers
        (0 "F.Cu" signal)
        (31 "B.Cu" signal)
        (44 "Edge.Cuts" user)
      )
      (net 0 "")
      (net 1 "SIG1")
      (net 2 "GND")

      (gr_line (start 100 100) (end 120 100) (layer "Edge.Cuts"))
      (gr_line (start 120 100) (end 120 112) (layer "Edge.Cuts"))
      (gr_arc (start 120 112) (mid 119.4142 113.4142) (end 118 114) (layer "Edge.Cuts"))
      (gr_line (start 118 114) (end 100 114) (layer "Edge.Cuts"))
      (gr_line (start 100 114) (end 100 100) (layer "Edge.Cuts"))

      (gr_circle (center 110 103) (end 111 103) (layer "Edge.Cuts"))

      (footprint "Test:U1"
        (at 104 108 90)
        (property "Reference" "U1")
        (pad "1" smd roundrect (at 0 0 90) (size 1.6 0.8) (roundrect_rratio 0.25) (layers "F.Cu" "F.Paste" "F.Mask") (net 1 "SIG1"))
        (pad "2" thru_hole oval (at 0 3 90) (size 1.6 1.2) (drill 0.7) (layers "*.Cu" "*.Mask") (net 2 "GND"))
      )
      (footprint "Test:J1"
        (at 116 108)
        (property "Reference" "J1")
        (pad "1" smd circle (at 0 0) (size 1.2 1.2) (layers "F.Cu") (net 1 "SIG1"))
        (pad "2" thru_hole circle (at 0 3) (size 1.4 1.4) (drill 0.7) (layers "*.Cu") (net 2 "GND"))
      )

      (zone
        (net 0)
        (layer "F.Cu")
        (name "ANTENNA_KO")
        (keepout (tracks not_allowed) (vias not_allowed) (pads allowed) (copperpour not_allowed))
        (polygon (pts (xy 109 106) (xy 111 106) (xy 111 108) (xy 109 108)))
      )

      (segment (start 104 108) (end 108 110) (width 0.25) (layer "F.Cu") (net 1))
      (arc (start 108 110) (mid 110 110.5) (end 112 110) (width 0.25) (layer "F.Cu") (net 1))
      (segment (start 112 110) (end 116 108) (width 0.25) (layer "F.Cu") (net 1))

      (zone
        (net 2)
        (net_name "GND")
        (layer "B.Cu")
        (connect_pads (clearance 0.2))
        (polygon (pts (xy 101 101) (xy 119 101) (xy 119 113) (xy 101 113)))
        (filled_polygon
          (layer "B.Cu")
          (pts (xy 101 105) (xy 119 105) (xy 119 113) (xy 101 113))
        )
      )
    )"#;

    #[test]
    fn loads_complex_kicad_board_and_reference_passes_drc() {
        let loaded = parse_kicad_pcb_str(SAMPLE_KICAD_8, None, &KicadLoadOptions::default())
            .expect("should parse valid KiCad 8 board");

        assert_eq!(loaded.metadata.format_version, Some(20240108));
        assert_eq!(loaded.board.layers.len(), 2);
        assert_eq!(loaded.board.nets.len(), 2);
        assert_eq!(loaded.board.pads.len(), 4);
        assert!(loaded.board.outline_polygon.is_some());
        assert_eq!(loaded.board.cutouts.len(), 1);
        assert_eq!(loaded.board.keepouts.len(), 1);
        assert_eq!(loaded.board.zones.len(), 1);
        assert_eq!(loaded.reference.zones.len(), 1);
        assert!(loaded.metadata.arcs_count == 1);
        assert!(loaded.reference.tracks.len() > 2); // arc tessellated into multiple tracks
        assert!(loaded.board.validate().is_ok());

        // Reference routing (tracks + arc + B.Cu GND zone fill) must pass independent DRC!
        let report = check_drc(&loaded.board, &loaded.reference);
        assert!(
            report.is_clean(),
            "reference routing should pass DRC cleanly, got: {:?}",
            report.violations
        );
        assert_eq!(report.metrics.routed_nets, 2);
        assert_eq!(report.metrics.total_nets, 2);
    }

    #[test]
    fn kicad_pro_rules_override_defaults() {
        let pro = r#"{
            "board": {
                "design_settings": {
                    "rules": {
                        "min_track_width": 0.127,
                        "min_clearance": 0.127,
                        "min_via_diameter": 0.45,
                        "min_through_hole_diameter": 0.2,
                        "min_copper_edge_clearance": 0.3
                    }
                }
            }
        }"#;
        let loaded =
            parse_kicad_pcb_str(SAMPLE_KICAD_8, Some(pro), &KicadLoadOptions::default()).unwrap();
        assert_eq!(loaded.metadata.rule_source, RuleSource::KicadPro);
        assert_eq!(loaded.board.rules.trace_width, Nm::from_mm(0.127));
        assert_eq!(loaded.board.rules.clearance, Nm::from_mm(0.127));
        assert_eq!(loaded.board.rules.via_diameter, Nm::from_mm(0.45));
        assert_eq!(loaded.board.rules.via_drill, Nm::from_mm(0.2));
        assert_eq!(loaded.board.rules.edge_clearance, Nm::from_mm(0.3));
    }

    #[test]
    fn loads_kicad_10_name_based_nets_footprint_keepouts_and_teardrops() {
        let src = r#"(kicad_pcb
          (version 20260206)
          (generator "pcbnew")
          (generator_version "10.0")
          (layers
            (0 "F.Cu" signal)
            (2 "B.Cu" signal)
            (25 "Edge.Cuts" user)
          )
          (gr_rect (start 0 0) (end 20 12) (layer "Edge.Cuts"))
          (footprint "Test:J1"
            (at 4 6)
            (property "Reference" "J1")
            (pad "1" smd roundrect (at 0 0) (size 1.4 0.8) (roundrect_rratio 0.25) (layers "F.Cu") (net "SIG1"))
            (pad "2" thru_hole oval (at 0 3) (size 1.6 1.2) (drill oval 0.7 1.1) (layers "*.Cu") (net "GND"))
            (zone
              (layer "F.Cu")
              (keepout (tracks not_allowed) (vias not_allowed) (pads not_allowed) (copperpour not_allowed))
              (polygon (pts (xy 9 4) (xy 11 4) (xy 11 6) (xy 9 6)))
            )
          )
          (footprint "Test:J2"
            (at 16 6)
            (property "Reference" "J2")
            (pad "1" smd circle (at 0 0) (size 1.2 1.2) (layers "F.Cu") (net "SIG1"))
            (pad "2" thru_hole circle (at 0 3) (size 1.4 1.4) (drill 0.7) (layers "*.Cu") (net "GND"))
          )
          (segment (start 4 6) (end 16 6) (width 0.25) (layer "F.Cu") (net "SIG1"))
          (via (at 10 9) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net "GND"))
          (zone
            (net "SIG1")
            (layer "F.Cu")
            (attr (teardrop (type padvia)))
            (polygon (pts (xy 3.8 5.8) (xy 4.5 5.9) (xy 4.5 6.1) (xy 3.8 6.2)))
            (filled_polygon (layer "F.Cu") (pts (xy 3.8 5.8) (xy 4.5 5.9) (xy 4.5 6.1) (xy 3.8 6.2)))
          )
          (zone
            (net "GND")
            (layer "B.Cu")
            (connect_pads (clearance 0.2))
            (polygon (pts (xy 1 1) (xy 19 1) (xy 19 11) (xy 1 11)))
            (filled_polygon (layer "B.Cu") (pts (xy 1 7) (xy 19 7) (xy 19 11) (xy 1 11)))
          )
        )"#;

        let loaded = parse_kicad_pcb_str(src, None, &KicadLoadOptions::default())
            .expect("should parse KiCad 10 board");
        assert_eq!(loaded.metadata.format_version, Some(20260206));
        assert_eq!(loaded.board.nets.len(), 2);
        assert_eq!(loaded.board.pads.len(), 4);
        assert_eq!(loaded.board.keepouts.len(), 1);
        assert_eq!(loaded.board.keepouts[0].name, "J1_KEEPOUT_1");
        // Only the GND copper pour is a Board.zones outline; the teardrop zone is excluded.
        assert_eq!(loaded.board.zones.len(), 1);
        assert_eq!(loaded.metadata.copper_zones_count, 1);
        // Both filled polygons (teardrop + GND pour) are preserved in reference copper.
        assert_eq!(loaded.reference.zones.len(), 2);
        // Teardrop has clearance=None; non-teardrop GND pour carries its connect_pads clearance (0.2mm).
        assert_eq!(loaded.reference.zones[0].clearance, None);
        assert_eq!(loaded.reference.zones[1].clearance, Some(Nm::from_mm(0.2)));
        assert_eq!(loaded.reference.tracks.len(), 1);
        assert_eq!(loaded.reference.vias.len(), 1);
        assert!(loaded.board.validate().is_ok());
    }

    #[test]
    fn parses_all_workspace_kicad_fixtures() {
        let fixtures_dir = Path::new(env!("CARGO_MANIFEST_DIR"))
            .parent()
            .and_then(Path::parent)
            .unwrap()
            .join("fixtures")
            .join("kicad");
        let mut paths: Vec<_> = fs::read_dir(&fixtures_dir)
            .expect("fixtures/kicad directory should exist")
            .filter_map(|e| e.ok().map(|e| e.path()))
            .filter(|p| {
                p.extension()
                    .and_then(|s| s.to_str())
                    .is_some_and(|ext| ext.eq_ignore_ascii_case("kicad_pcb"))
            })
            .collect();
        paths.sort();
        assert!(
            !paths.is_empty(),
            "expected at least one .kicad_pcb fixture"
        );

        for path in paths {
            let loaded = load_kicad_pcb_file(&path, &KicadLoadOptions::default())
                .unwrap_or_else(|e| panic!("failed to parse {}: {e}", path.display()));
            loaded
                .board
                .validate()
                .unwrap_or_else(|e| panic!("invalid board {}: {e}", path.display()));
            assert!(
                !loaded.board.nets.is_empty(),
                "{} parsed with 0 nets",
                path.display()
            );
            assert!(
                !loaded.board.pads.is_empty(),
                "{} parsed with 0 pads",
                path.display()
            );
            assert!(
                !loaded.reference.tracks.is_empty(),
                "{} parsed with 0 tracks",
                path.display()
            );
            println!(
                "  parsed {:<24} v={:<8} layers={} nets={:<3} pads={:<4} segs={:<4} arcs={:<4} vias={:<4} pours={} keepouts={} filled_polys={}",
                loaded.board.name,
                loaded.metadata.format_version.unwrap_or(0),
                loaded.board.layers.len(),
                loaded.board.nets.len(),
                loaded.board.pads.len(),
                loaded.metadata.segments_count,
                loaded.metadata.arcs_count,
                loaded.metadata.vias_count,
                loaded.metadata.copper_zones_count,
                loaded.metadata.keepouts_count,
                loaded.metadata.filled_polygons_count,
            );
        }
    }

    #[test]
    fn warns_once_when_pads_lie_outside_edge_cuts_substrate() {
        // Baseline board with all pads inside substrate emits no substrate warning.
        let clean = parse_kicad_pcb_str(SAMPLE_KICAD_8, None, &KicadLoadOptions::default())
            .expect("clean sample should parse");
        assert!(
            !clean
                .warnings
                .iter()
                .any(|w| w.contains("Edge.Cuts substrate")),
            "unexpected substrate warning on clean board: {:?}",
            clean.warnings
        );

        // Two pads outside substrate: one overhanging the Edge.Cuts outline, one inside a cutout.
        let two_outside = r#"(kicad_pcb
          (version 20240108)
          (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
          (net 0 "")
          (net 1 "SIG1")
          (gr_rect (start 0 0) (end 20 10) (layer "Edge.Cuts"))
          (gr_circle (center 10 5) (end 12 5) (layer "Edge.Cuts"))
          (footprint "Test:J1"
            (at 21 5)
            (property "Reference" "J1")
            (pad "1" smd circle (at 0 0) (size 1.0 1.0) (layers "F.Cu") (net 1 "SIG1"))
          )
          (footprint "Test:MH1"
            (at 10 5)
            (property "Reference" "MH1")
            (pad "" np_thru_hole circle (at 0 0) (size 2.0 2.0) (drill 2.0) (layers "*.Cu" "*.Mask"))
          )
          (footprint "Test:U1"
            (at 4 5)
            (property "Reference" "U1")
            (pad "1" smd circle (at 0 0) (size 1.0 1.0) (layers "F.Cu") (net 1 "SIG1"))
          )
        )"#;
        let loaded = parse_kicad_pcb_str(two_outside, None, &KicadLoadOptions::default())
            .expect("should parse board with overhanging and cutout-centered pads");
        assert_eq!(loaded.board.validate(), Ok(()));
        let sub_warnings: Vec<_> = loaded
            .warnings
            .iter()
            .filter(|w| w.contains("Edge.Cuts substrate"))
            .collect();
        assert_eq!(sub_warnings.len(), 1);
        assert_eq!(
            sub_warnings[0],
            "2 pad(s) lie outside the Edge.Cuts substrate (e.g. J1.1, MH1.NPTH)"
        );

        // Six pads outside substrate: single summary warning lists count 6 and caps samples at 5.
        let six_outside = r#"(kicad_pcb
          (version 20240108)
          (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
          (net 0 "")
          (net 1 "SIG1")
          (gr_rect (start 0 0) (end 20 10) (layer "Edge.Cuts"))
          (footprint "Test:J1"
            (at 21 1)
            (property "Reference" "J1")
            (pad "1" smd circle (at 0 0) (size 1.0 1.0) (layers "F.Cu") (net 1 "SIG1"))
            (pad "2" smd circle (at 0 1) (size 1.0 1.0) (layers "F.Cu") (net 1 "SIG1"))
            (pad "3" smd circle (at 0 2) (size 1.0 1.0) (layers "F.Cu") (net 1 "SIG1"))
            (pad "4" smd circle (at 0 3) (size 1.0 1.0) (layers "F.Cu") (net 1 "SIG1"))
            (pad "5" smd circle (at 0 4) (size 1.0 1.0) (layers "F.Cu") (net 1 "SIG1"))
            (pad "6" smd circle (at 0 5) (size 1.0 1.0) (layers "F.Cu") (net 1 "SIG1"))
          )
        )"#;
        let loaded6 = parse_kicad_pcb_str(six_outside, None, &KicadLoadOptions::default())
            .expect("should parse board with 6 out-of-substrate pads");
        assert_eq!(loaded6.board.validate(), Ok(()));
        let sub_warnings6: Vec<_> = loaded6
            .warnings
            .iter()
            .filter(|w| w.contains("Edge.Cuts substrate"))
            .collect();
        assert_eq!(sub_warnings6.len(), 1);
        assert_eq!(
            sub_warnings6[0],
            "6 pad(s) lie outside the Edge.Cuts substrate (e.g. J1.1, J1.2, J1.3, J1.4, J1.5)"
        );
    }

    #[test]
    fn clamps_roundrect_corner_radius_in_nm_and_negative_zone_clearance() {
        let src = r#"(kicad_pcb
          (version 20240108)
          (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
          (net 0 "")
          (net 1 "SIG1")
          (net 2 "GND")
          (gr_rect (start 0 0) (end 20 10) (layer "Edge.Cuts"))
          (footprint "Test:U1"
            (at 5 5)
            (property "Reference" "U1")
            (pad "1" smd roundrect (at 0 0) (size 1.000001 2.0) (roundrect_rratio 0.5) (layers "F.Cu") (net 1 "SIG1"))
            (pad "2" smd roundrect (at 3 0) (size 2.0 1.000001) (roundrect_rratio 0.5) (layers "F.Cu") (net 1 "SIG1"))
            (pad "3" smd roundrect (at 6 0) (size 1.0 2.0) (roundrect_rratio 0.25) (layers "F.Cu") (net 2 "GND"))
          )
          (zone
            (net 2)
            (layer "B.Cu")
            (connect_pads (clearance -0.15))
            (polygon (pts (xy 1 1) (xy 19 1) (xy 19 9) (xy 1 9)))
          )
          (zone
            (net 1)
            (layer "F.Cu")
            (connect_pads (clearance 0.25))
            (polygon (pts (xy 1 1) (xy 19 1) (xy 19 9) (xy 1 9)))
          )
        )"#;
        let loaded = parse_kicad_pcb_str(src, None, &KicadLoadOptions::default())
            .expect("should parse odd-nm roundrect and negative zone clearance");
        assert_eq!(loaded.board.validate(), Ok(()));

        // Odd-nm width/height with rratio=0.5 clamps corner_radius to floor(1_000_001 / 2) = 500_000 nm.
        assert_eq!(
            loaded.board.pads[0].shape,
            PadShape::RoundRect {
                width: Nm(1_000_001),
                height: Nm(2_000_000),
                corner_radius: Nm(500_000),
            }
        );
        assert_eq!(
            loaded.board.pads[1].shape,
            PadShape::RoundRect {
                width: Nm(2_000_000),
                height: Nm(1_000_001),
                corner_radius: Nm(500_000),
            }
        );
        // Normal rratio=0.25 is preserved without clamping.
        assert_eq!(
            loaded.board.pads[2].shape,
            PadShape::RoundRect {
                width: Nm(1_000_000),
                height: Nm(2_000_000),
                corner_radius: Nm(250_000),
            }
        );

        // Negative zone clearance is clamped to 0, positive clearance is preserved.
        assert_eq!(loaded.board.zones.len(), 2);
        assert_eq!(loaded.board.zones[0].clearance, Nm::ZERO);
        assert_eq!(loaded.board.zones[1].clearance, Nm::from_mm(0.25));
    }

    #[test]
    fn allow_blind_buried_vias_rule_resolution_precedence() {
        let make_4l_pcb = |setup_line: &str, via_layers: &str| {
            format!(
                r#"(kicad_pcb
                  (version 20240108)
                  (layers
                    (0 "F.Cu" signal)
                    (1 "In1.Cu" signal)
                    (2 "In2.Cu" signal)
                    (31 "B.Cu" signal)
                    (44 "Edge.Cuts" user)
                  )
                  (setup
                    {setup_line}
                  )
                  (net 0 "")
                  (net 1 "SIG1")
                  (gr_rect (start 0 0) (end 20 10) (layer "Edge.Cuts"))
                  (footprint "Test:J1"
                    (at 4 5)
                    (property "Reference" "J1")
                    (pad "1" smd circle (at 0 0) (size 1.0 1.0) (layers "F.Cu") (net 1 "SIG1"))
                  )
                  (footprint "Test:J2"
                    (at 16 5)
                    (property "Reference" "J2")
                    (pad "1" smd circle (at 0 0) (size 1.0 1.0) (layers "F.Cu") (net 1 "SIG1"))
                  )
                  (segment (start 4 5) (end 16 5) (width 0.25) (layer "F.Cu") (net 1))
                  (via (at 10 5) (size 0.6) (drill 0.3) (layers {via_layers}) (net 1))
                )"#
            )
        };

        // Default / copper inference: through-via-only board stays false.
        let through_only = make_4l_pcb("", r#""F.Cu" "B.Cu""#);
        let loaded_through =
            parse_kicad_pcb_str(&through_only, None, &KicadLoadOptions::default()).unwrap();
        assert!(!loaded_through.board.rules.allow_blind_buried_vias);
        assert_eq!(loaded_through.metadata.rule_source, RuleSource::Default);

        // Copper inference: 4-layer board without .kicad_pro or setup flag infers true from blind via.
        let with_blind = make_4l_pcb("", r#""F.Cu" "In1.Cu""#);
        let loaded_inferred =
            parse_kicad_pcb_str(&with_blind, None, &KicadLoadOptions::default()).unwrap();
        assert!(loaded_inferred.board.rules.allow_blind_buried_vias);
        assert_eq!(
            loaded_inferred.metadata.rule_source,
            RuleSource::InferredFromCopper
        );

        // Level 1: Legacy `(setup (blind_buried_vias_allowed yes|no))`.
        let setup_yes = make_4l_pcb("(blind_buried_vias_allowed yes)", r#""F.Cu" "B.Cu""#);
        let loaded_setup_yes =
            parse_kicad_pcb_str(&setup_yes, None, &KicadLoadOptions::default()).unwrap();
        assert!(loaded_setup_yes.board.rules.allow_blind_buried_vias);
        assert_eq!(
            loaded_setup_yes.metadata.rule_source,
            RuleSource::KicadPcbSetup
        );

        // Explicit `(blind_buried_vias_allowed no)` takes precedence over copper inference.
        let setup_no_with_blind =
            make_4l_pcb("(blind_buried_vias_allowed no)", r#""F.Cu" "In1.Cu""#);
        let loaded_setup_no =
            parse_kicad_pcb_str(&setup_no_with_blind, None, &KicadLoadOptions::default()).unwrap();
        assert!(!loaded_setup_no.board.rules.allow_blind_buried_vias);
        assert_eq!(
            loaded_setup_no.metadata.rule_source,
            RuleSource::KicadPcbSetup
        );

        // Level 2a: `.kicad_pro` KiCad 6-9 unified `allow_blind_buried_vias` overrides legacy setup.
        let pro_k8_false =
            r#"{"board":{"design_settings":{"rules":{"allow_blind_buried_vias":false}}}}"#;
        let loaded_k8_false =
            parse_kicad_pcb_str(&setup_yes, Some(pro_k8_false), &KicadLoadOptions::default())
                .unwrap();
        assert!(!loaded_k8_false.board.rules.allow_blind_buried_vias);
        assert_eq!(loaded_k8_false.metadata.rule_source, RuleSource::KicadPro);

        let pro_k8_true =
            r#"{"board":{"design_settings":{"rules":{"allow_blind_buried_vias":true}}}}"#;
        let loaded_k8_true = parse_kicad_pcb_str(
            &through_only,
            Some(pro_k8_true),
            &KicadLoadOptions::default(),
        )
        .unwrap();
        assert!(loaded_k8_true.board.rules.allow_blind_buried_vias);
        assert_eq!(loaded_k8_true.metadata.rule_source, RuleSource::KicadPro);

        // `.kicad_pro` true also overrides legacy `(setup (blind_buried_vias_allowed no))`.
        let loaded_k8_overrides_no = parse_kicad_pcb_str(
            &setup_no_with_blind,
            Some(pro_k8_true),
            &KicadLoadOptions::default(),
        )
        .unwrap();
        assert!(loaded_k8_overrides_no.board.rules.allow_blind_buried_vias);
        assert_eq!(
            loaded_k8_overrides_no.metadata.rule_source,
            RuleSource::KicadPro
        );

        // Level 2b: `.kicad_pro` KiCad 10 fallback `allow_blind_vias || allow_buried_vias`
        // (including partial KiCad 10 JSON with only one key present).
        let pro_k10_blind = r#"{"board":{"design_settings":{"rules":{"allow_blind_vias":true,"allow_buried_vias":false}}}}"#;
        let loaded_k10_blind = parse_kicad_pcb_str(
            &through_only,
            Some(pro_k10_blind),
            &KicadLoadOptions::default(),
        )
        .unwrap();
        assert!(loaded_k10_blind.board.rules.allow_blind_buried_vias);
        assert_eq!(loaded_k10_blind.metadata.rule_source, RuleSource::KicadPro);

        let pro_k10_buried_only =
            r#"{"board":{"design_settings":{"rules":{"allow_buried_vias":true}}}}"#;
        let loaded_k10_buried = parse_kicad_pcb_str(
            &through_only,
            Some(pro_k10_buried_only),
            &KicadLoadOptions::default(),
        )
        .unwrap();
        assert!(loaded_k10_buried.board.rules.allow_blind_buried_vias);
        assert_eq!(loaded_k10_buried.metadata.rule_source, RuleSource::KicadPro);

        let pro_k10_neither = r#"{"board":{"design_settings":{"rules":{"allow_blind_vias":false,"allow_buried_vias":false}}}}"#;
        let loaded_k10_neither = parse_kicad_pcb_str(
            &setup_yes,
            Some(pro_k10_neither),
            &KicadLoadOptions::default(),
        )
        .unwrap();
        assert!(!loaded_k10_neither.board.rules.allow_blind_buried_vias);
        assert_eq!(
            loaded_k10_neither.metadata.rule_source,
            RuleSource::KicadPro
        );

        // Unified key takes precedence over KiCad 10 split keys if both are present.
        let pro_both = r#"{"board":{"design_settings":{"rules":{"allow_blind_buried_vias":false,"allow_blind_vias":true}}}}"#;
        let loaded_both =
            parse_kicad_pcb_str(&through_only, Some(pro_both), &KicadLoadOptions::default())
                .unwrap();
        assert!(!loaded_both.board.rules.allow_blind_buried_vias);

        // When `.kicad_pro` is present, copper inference does NOT override it.
        let pro_other_rule = r#"{"board":{"design_settings":{"rules":{"min_track_width":0.2}}}}"#;
        let loaded_pro_no_infer = parse_kicad_pcb_str(
            &with_blind,
            Some(pro_other_rule),
            &KicadLoadOptions::default(),
        )
        .unwrap();
        assert!(!loaded_pro_no_infer.board.rules.allow_blind_buried_vias);
        assert_eq!(
            loaded_pro_no_infer.metadata.rule_source,
            RuleSource::KicadPro
        );

        // Level 4: Explicit `DesignRulesOverride` takes highest precedence over `.kicad_pro`.
        let mut opts_force_false = KicadLoadOptions::default();
        opts_force_false.rules_override.allow_blind_buried_vias = Some(false);
        let loaded_ov_false =
            parse_kicad_pcb_str(&with_blind, Some(pro_k8_true), &opts_force_false).unwrap();
        assert!(!loaded_ov_false.board.rules.allow_blind_buried_vias);
        assert_eq!(loaded_ov_false.metadata.rule_source, RuleSource::Override);

        let mut opts_force_true = KicadLoadOptions::default();
        opts_force_true.rules_override.allow_blind_buried_vias = Some(true);
        let loaded_ov_true =
            parse_kicad_pcb_str(&through_only, Some(pro_k8_false), &opts_force_true).unwrap();
        assert!(loaded_ov_true.board.rules.allow_blind_buried_vias);
        assert_eq!(loaded_ov_true.metadata.rule_source, RuleSource::Override);
    }

    #[test]
    fn transform_fp_point_dedup_and_arc_tessellation() {
        // Zero rotation fast path.
        let p0 = transform_fp_point(10.0, 20.0, 0.0, 3.0, 4.0);
        assert!((p0.0 - 13.0).abs() < 1e-9 && (p0.1 - 24.0).abs() < 1e-9);

        // 30-degree rotation exercises both cos and sin terms with distinct signs.
        let p30 = transform_fp_point(10.0, 20.0, 30.0, 4.0, 2.0);
        let rad = 30.0_f64.to_radians();
        let ex = 10.0 + 4.0 * rad.cos() + 2.0 * rad.sin();
        let ey = 20.0 - 4.0 * rad.sin() + 2.0 * rad.cos();
        assert!((p30.0 - ex).abs() < 1e-9);
        assert!((p30.1 - ey).abs() < 1e-9);

        // push_dedup_mm drops near-duplicates (< 1e-5) and keeps distinct points.
        let mut pts = Vec::new();
        push_dedup_mm(&mut pts, (1.0, 2.0));
        push_dedup_mm(&mut pts, (1.0 + 1e-6, 2.0));
        push_dedup_mm(&mut pts, (1.01, 2.0));
        assert_eq!(pts.len(), 2);

        // Collinear arc returns 3-point polyline directly.
        let col = tessellate_arc_mm((0.0, 0.0), (5.0, 0.0), (10.0, 0.0), 0.05);
        assert_eq!(col, vec![(0.0, 0.0), (5.0, 0.0), (10.0, 0.0)]);

        // Quarter-circle arc (both CCW and CW) stays on radius 10.0 within tol_mm.
        let r = 10.0_f64;
        let mid_ccw = (
            r * std::f64::consts::FRAC_PI_4.cos(),
            r * std::f64::consts::FRAC_PI_4.sin(),
        );
        let arc_ccw = tessellate_arc_mm((r, 0.0), mid_ccw, (0.0, r), 0.02);
        assert!(arc_ccw.len() >= 5);
        for &(x, y) in &arc_ccw {
            assert!((x.hypot(y) - r).abs() < 1e-6);
        }
        let arc_cw = tessellate_arc_mm((0.0, r), mid_ccw, (r, 0.0), 0.02);
        assert_eq!(arc_cw.len(), arc_ccw.len());
    }

    #[test]
    fn fallback_bounds_without_edge_cuts_and_open_segment_chaining() {
        // Board with no Edge.Cuts exercises compute_fallback_bounds_mm across pads, tracks, vias.
        let no_edge_pcb = r#"
        (kicad_pcb (version 20240108) (generator pcbnew)
          (layers
            (0 "F.Cu" signal)
            (31 "B.Cu" signal)
          )
          (net 0 "")
          (net 1 "SIG")
          (footprint "R_0603" (layer "F.Cu") (at 10 10 90)
            (property "Reference" "R1")
            (pad "1" thru_hole oval (at 1 0) (size 1.6 1.2) (drill oval 0.8 0.6) (layers "*.Cu") (net 1 "SIG"))
            (pad "2" smd roundrect (at -1 0) (size 1.0 0.8) (roundrect_rratio 0.25) (layers "F.Cu") (net 1 "SIG"))
          )
          (segment (start 10 10) (end 20 15) (width 0.25) (layer "F.Cu") (net 1))
          (via (at 20 15) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net 1))
        )
        "#;
        let loaded = parse_kicad_pcb_str(no_edge_pcb, None, &KicadLoadOptions::default()).unwrap();
        assert!(loaded.board.outline.width() > Nm::from_mm(10.0));
        assert!(loaded.board.outline.height() > Nm::from_mm(5.0));
        assert_eq!(loaded.board.pads.len(), 2);
        assert_eq!(loaded.board.pads[0].drill, Some(Nm::from_mm(0.8)));

        // Board with Edge.Cuts formed from 4 unordered gr_line segments exercises chain_open_segments_mm.
        let chained_edge_pcb = r#"
        (kicad_pcb (version 20240108) (generator pcbnew)
          (layers
            (0 "F.Cu" signal)
            (31 "B.Cu" signal)
          )
          (net 0 "")
          (gr_line (start 0 0) (end 20 0) (layer "Edge.Cuts"))
          (gr_line (start 20 10) (end 0 10) (layer "Edge.Cuts"))
          (gr_line (start 20 0) (end 20 10) (layer "Edge.Cuts"))
          (gr_line (start 0 10) (end 0 0) (layer "Edge.Cuts"))
        )
        "#;
        let chained =
            parse_kicad_pcb_str(chained_edge_pcb, None, &KicadLoadOptions::default()).unwrap();
        assert_eq!(chained.board.outline.width(), Nm::from_mm(20.0));
        assert_eq!(chained.board.outline.height(), Nm::from_mm(10.0));
    }

    #[test]
    fn via_layers_default_to_stackup_outer_layers_on_four_layer_board() {
        let pcb = r#"
        (kicad_pcb (version 20240108) (generator pcbnew)
          (layers
            (0 "F.Cu" signal)
            (1 "In1.Cu" signal)
            (2 "In2.Cu" signal)
            (31 "B.Cu" signal)
            (44 "Edge.Cuts" user)
          )
          (net 0 "")
          (net 1 "SIG")
          (gr_rect (start 0 0) (end 20 10) (layer "Edge.Cuts"))
          (via (at 5 5) (size 0.6) (drill 0.3) (net 1))
          (via (at 10 5) (size 0.6) (drill 0.3) (layers "B.Cu" "In1.Cu") (net 1))
        )
        "#;
        let loaded = parse_kicad_pcb_str(pcb, None, &KicadLoadOptions::default()).unwrap();
        assert_eq!(loaded.board.top_layer(), Some(LayerId(0)));
        assert_eq!(loaded.board.bottom_layer(), Some(LayerId(3)));
        assert_eq!(loaded.reference.vias.len(), 2);
        // Via without (layers ...) defaults to full stackup F.Cu..=B.Cu (L0..=L3).
        assert_eq!(loaded.reference.vias[0].start_layer, LayerId(0));
        assert_eq!(loaded.reference.vias[0].end_layer, LayerId(3));
        // Explicit reversed layers normalize to (min, max) = L1..=L3.
        assert_eq!(loaded.reference.vias[1].start_layer, LayerId(1));
        assert_eq!(loaded.reference.vias[1].end_layer, LayerId(3));
    }
}
