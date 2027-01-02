use std::collections::{BTreeMap, HashMap, HashSet};

use pcb_core::{
    DrillShape, IslandRemoval, Layer, LayerId, LayerRole, LayerSet, Net, NetId, Nm, PadConnection,
    PadIdentity, PadMaskSides, PadProperty, PadShape, Point, ViaKind, ViaProtection, ZoneOutline,
};

use crate::sexpr::{SExpr, children_in, find_child_in};

use super::geometry::{
    build_custom_pad_polygons, build_trapezoid_pad_polygon, parse_at_opt_rot, parse_pts_mm,
    parse_xy, transform_fp_point,
};
use super::{KicadNetEncoding, RawBoardCollector};

pub(super) struct NetRegistry<'a> {
    ignored: HashSet<&'a str>,
    nets: Vec<Net>,
    id_map: HashMap<u32, NetId>,
    name_map: HashMap<String, NetId>,
    kicad_net_ids: BTreeMap<String, u32>,
    saw_integer_nets: bool,
}

impl<'a> NetRegistry<'a> {
    pub(super) fn new(ignore_nets: &'a [String]) -> Self {
        Self {
            ignored: ignore_nets.iter().map(String::as_str).collect(),
            nets: Vec::new(),
            id_map: HashMap::new(),
            name_map: HashMap::new(),
            kicad_net_ids: BTreeMap::new(),
            saw_integer_nets: false,
        }
    }

    pub(super) fn register_declared(&mut self, k_num: u32, name: &str) {
        self.saw_integer_nets = true;
        if k_num == 0 || name.is_empty() {
            return;
        }
        self.kicad_net_ids.entry(name.to_string()).or_insert(k_num);
        if self.ignored.contains(name) {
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
    pub(super) fn resolve_expr(&mut self, net_expr: Option<&[SExpr<'_>]>) -> Option<NetId> {
        let expr = net_expr?;
        let first = expr.get(1)?;
        if let Some(k_num) = first.as_u32() {
            if expr.get(2).is_some() {
                self.saw_integer_nets = true;
            }
            if k_num == 0 {
                return None;
            }
            if let Some(&id) = self.id_map.get(&k_num) {
                return Some(id);
            }
            if let Some(name) = expr.get(2).and_then(SExpr::as_atom) {
                if !name.is_empty() {
                    self.kicad_net_ids.entry(name.to_string()).or_insert(k_num);
                }
                if let Some(id) = self.intern_name(name) {
                    self.id_map.insert(k_num, id);
                    return Some(id);
                }
            }
            return None;
        }
        let name = first.as_atom()?;
        self.intern_name(name)
    }

    pub(super) fn into_parts(self) -> (Vec<Net>, HashMap<String, NetId>, KicadNetEncoding) {
        let encoding = if self.saw_integer_nets {
            KicadNetEncoding::IntegerIds(self.kicad_net_ids)
        } else {
            KicadNetEncoding::ByName
        };
        (self.nets, self.name_map, encoding)
    }
}

pub(super) fn is_teardrop_zone(zone: &[SExpr<'_>]) -> bool {
    find_child_in(zone, "attr")
        .and_then(|attr| find_child_in(attr, "teardrop"))
        .is_some()
}

/// Maximum number of per-pad diagnostic warnings (approximated pad shapes and
/// unsupported per-pad thermal relief overrides) emitted per imported board.
pub(super) const MAX_PAD_WARNINGS: usize = 16;

pub(super) fn parse_keepout_zone(
    zone: &[SExpr<'_>],
    fallback_name: String,
    layer_map: &HashMap<String, LayerId>,
    total_layers: usize,
    arc_tol: f64,
    arc_cap_hits: &mut usize,
) -> Option<RawKeepout> {
    let ko = find_child_in(zone, "keepout")?;
    let zone_layer_set = parse_zone_layers(zone, layer_map, total_layers)?;
    // KiCad 6-10 asymmetric omitted-flag defaults (ADR-0003):
    // tracks/vias default to not_allowed (true); copperpour defaults to allowed (false).
    let tracks = find_child_in(ko, "tracks")
        .and_then(|v| v.get(1)?.as_atom())
        .is_none_or(|val| val == "not_allowed");
    let vias = find_child_in(ko, "vias")
        .and_then(|v| v.get(1)?.as_atom())
        .is_none_or(|val| val == "not_allowed");
    let copper_pours = find_child_in(ko, "copperpour")
        .and_then(|v| v.get(1)?.as_atom())
        .is_some_and(|val| val == "not_allowed");
    let restrictions = pcb_core::KeepoutRestrictions {
        tracks,
        vias,
        copper_pours,
    };
    if !restrictions.any() {
        return None;
    }
    let poly_expr = find_child_in(zone, "polygon")?;
    let pts_expr = find_child_in(poly_expr, "pts")?;
    let pts = parse_pts_mm(pts_expr, arc_tol, arc_cap_hits);
    let name = find_child_in(zone, "name")
        .and_then(|n| n.get(1)?.as_atom())
        .filter(|s| !s.is_empty())
        .map(ToOwned::to_owned)
        .unwrap_or(fallback_name);
    Some(RawKeepout {
        name,
        pts,
        layers: zone_layer_set,
        restrictions,
    })
}

pub(super) struct RawPad {
    pub(super) name: String,
    pub(super) identity: Option<PadIdentity>,
    pub(super) property: PadProperty,
    pub(super) mask_layers: PadMaskSides,
    pub(super) pos: (f64, f64),
    pub(super) copper_offset: Point,
    pub(super) shape: PadShape,
    pub(super) rotation_mdeg: i32,
    pub(super) layers: LayerSet,
    pub(super) net: Option<NetId>,
    pub(super) drill: Option<DrillShape>,
    pub(super) is_plated_tht: bool,
    pub(super) zone_connect: Option<PadConnection>,
    pub(super) clearance: Option<Nm>,
    pub(super) die_length: Nm,
    pub(super) remove_unused_layers: bool,
    pub(super) keep_end_layers: bool,
    pub(super) teardrops_enabled: bool,
}

#[derive(Copy, Clone, Debug, Default)]
pub(super) struct RawViaProtectionOverride {
    pub(super) tented_front: Option<bool>,
    pub(super) tented_back: Option<bool>,
    pub(super) filled: Option<bool>,
    pub(super) capped: Option<bool>,
}

impl RawViaProtectionOverride {
    pub(super) fn resolve(self, board_default: ViaProtection) -> Option<ViaProtection> {
        if self.tented_front.is_none()
            && self.tented_back.is_none()
            && self.filled.is_none()
            && self.capped.is_none()
        {
            return None;
        }
        Some(ViaProtection {
            tented_front: self.tented_front.unwrap_or(board_default.tented_front),
            tented_back: self.tented_back.unwrap_or(board_default.tented_back),
            filled: self.filled.unwrap_or(board_default.filled),
            capped: self.capped.unwrap_or(board_default.capped),
        })
    }
}

pub(super) struct RawTrack {
    pub(super) net: NetId,
    pub(super) layer: LayerId,
    pub(super) start: (f64, f64),
    pub(super) end: (f64, f64),
    pub(super) width_mm: f64,
}

pub(super) struct RawVia {
    pub(super) net: NetId,
    pub(super) pos: (f64, f64),
    pub(super) diameter_mm: f64,
    pub(super) drill_mm: f64,
    pub(super) start_layer: LayerId,
    pub(super) end_layer: LayerId,
    pub(super) protection_override: RawViaProtectionOverride,
    pub(super) kind: ViaKind,
    pub(super) remove_unused_layers: bool,
    pub(super) keep_end_layers: bool,
}

/// Parse a KiCad boolean child flag supporting both KiCad 8–10 `(tag yes|no)` and
/// KiCad 6–7 bare `(tag)` presence syntax.
pub(super) fn parse_kicad_bool_flag(parent: &[SExpr<'_>], tag: &str) -> Option<bool> {
    let expr = find_child_in(parent, tag)?;
    match expr.get(1).and_then(SExpr::as_atom) {
        None => Some(true),
        Some("yes" | "true") => Some(true),
        Some("no" | "false") => Some(false),
        Some(_) => None,
    }
}

/// Parse the optional via kind atom at index 1 of `(via [blind|micro] ...)`.
pub(super) fn parse_via_kind(via: &[SExpr<'_>]) -> ViaKind {
    match via.get(1).and_then(SExpr::as_atom) {
        Some("micro") => ViaKind::Micro,
        _ => ViaKind::Standard,
    }
}

pub(super) struct RawKeepout {
    pub(super) name: String,
    pub(super) pts: Vec<(f64, f64)>,
    pub(super) layers: LayerSet,
    pub(super) restrictions: pcb_core::KeepoutRestrictions,
}

pub(super) struct RawZoneOutline {
    pub(super) net: NetId,
    pub(super) layer: LayerId,
    pub(super) pts: Vec<(f64, f64)>,
    pub(super) clearance_mm: f64,
    pub(super) priority: u32,
    pub(super) pad_connection: PadConnection,
    pub(super) min_thickness_mm: f64,
    pub(super) thermal_gap_mm: f64,
    pub(super) thermal_bridge_width_mm: f64,
    pub(super) island_removal: IslandRemoval,
    pub(super) min_resolved_spokes: Option<u8>,
}

pub(super) struct ZonePourRules {
    pub(super) clearance_mm: f64,
    pub(super) priority: u32,
    pub(super) pad_connection: PadConnection,
    pub(super) min_thickness_mm: f64,
    pub(super) thermal_gap_mm: f64,
    pub(super) thermal_bridge_width_mm: f64,
    pub(super) island_removal: IslandRemoval,
    pub(super) min_resolved_spokes: Option<u8>,
}

/// KiCad default minimum island area (`10.0 mm²`) when `island_removal_mode == 2`
/// (`AREA`) omits `(island_area_min ...)`.
const DEFAULT_ISLAND_AREA_MIN_MM2: f64 = 10.0;

pub(super) fn parse_zone_pour_rules(
    zone: &[SExpr<'_>],
    zone_desc: &str,
    warnings: &mut Vec<String>,
) -> ZonePourRules {
    let priority = match find_child_in(zone, "priority") {
        Some(expr) => match expr.get(1).and_then(SExpr::as_u32) {
            Some(p) => p,
            None => {
                warnings.push(format!(
                    "{zone_desc} has invalid (priority ...); defaulting to 0"
                ));
                0
            }
        },
        None => 0,
    };

    let mut pad_connection = PadConnection::Thermal;
    let mut clearance_mm = ZoneOutline::DEFAULT_CLEARANCE.as_mm();
    if let Some(cp) = find_child_in(zone, "connect_pads") {
        if let Some(mode_atom) = cp.get(1).and_then(SExpr::as_atom) {
            pad_connection = match mode_atom {
                "yes" => PadConnection::Solid,
                "no" => PadConnection::None,
                "thru_hole_only" => PadConnection::ThruHoleOnly,
                other => {
                    warnings.push(format!(
                        "{zone_desc} has unrecognized connect_pads mode '{other}'; defaulting to thermal"
                    ));
                    PadConnection::Thermal
                }
            };
        }
        if let Some(c) = find_child_in(cp, "clearance").and_then(|c| c.get(1)?.as_f64()) {
            clearance_mm = c.max(0.0);
        }
    }

    let default_mt = ZoneOutline::DEFAULT_MIN_THICKNESS.as_mm();
    let min_thickness_mm =
        match find_child_in(zone, "min_thickness").and_then(|m| m.get(1)?.as_f64()) {
            Some(mt) if Nm::from_mm(mt) > Nm::ZERO => mt,
            Some(mt) => {
                warnings.push(format!(
                    "{zone_desc} has non-positive min_thickness {mt}; defaulting to {default_mt}mm"
                ));
                default_mt
            }
            None => default_mt,
        };

    let default_tg = ZoneOutline::DEFAULT_THERMAL_GAP.as_mm();
    let default_tbw = ZoneOutline::DEFAULT_THERMAL_BRIDGE_WIDTH.as_mm();
    let mut thermal_gap_mm = default_tg;
    let mut thermal_bridge_width_mm = default_tbw;
    let mut island_removal = IslandRemoval::Always;
    let parse_min_spokes = |parent: &[SExpr<'_>],
                            ctx_label: &str,
                            warnings: &mut Vec<String>|
     -> Option<u8> {
        let expr = find_child_in(parent, "min_resolved_spokes")?;
        match expr
            .get(1)
            .and_then(SExpr::as_u32)
            .and_then(|v| u8::try_from(v).ok())
        {
            Some(v) => Some(v),
            None => {
                warnings.push(format!(
                        "{zone_desc} has invalid {ctx_label}(min_resolved_spokes ...); ignoring override"
                    ));
                None
            }
        }
    };
    let mut min_resolved_spokes = parse_min_spokes(zone, "", warnings);

    if let Some(fill) = find_child_in(zone, "fill") {
        if let Some(mode) = find_child_in(fill, "mode").and_then(|m| m.get(1)?.as_atom())
            && mode != "solid"
        {
            warnings.push(format!(
                "{zone_desc} uses unsupported fill mode '{mode}'; treating as solid fill"
            ));
        }

        if let Some(smoothing) = find_child_in(fill, "smoothing").and_then(|s| s.get(1)?.as_atom())
            && smoothing != "none"
        {
            warnings.push(format!(
                "{zone_desc} uses unsupported corner smoothing '{smoothing}'; ignoring smoothing"
            ));
        }

        if let Some(tg) = find_child_in(fill, "thermal_gap").and_then(|g| g.get(1)?.as_f64()) {
            if tg >= 0.0 {
                thermal_gap_mm = tg;
            } else {
                warnings.push(format!(
                    "{zone_desc} has negative thermal_gap {tg}; clamping to 0mm"
                ));
                thermal_gap_mm = 0.0;
            }
        }

        if let Some(tbw) =
            find_child_in(fill, "thermal_bridge_width").and_then(|w| w.get(1)?.as_f64())
        {
            if Nm::from_mm(tbw) > Nm::ZERO {
                thermal_bridge_width_mm = tbw;
            } else {
                warnings.push(format!(
                    "{zone_desc} has non-positive thermal_bridge_width {tbw}; defaulting to {default_tbw}mm"
                ));
            }
        }

        if let Some(mode_expr) = find_child_in(fill, "island_removal_mode") {
            match mode_expr.get(1).and_then(SExpr::as_i64) {
                Some(0) => island_removal = IslandRemoval::Always,
                Some(1) => island_removal = IslandRemoval::Never,
                Some(2) => {
                    let area_mm2 = find_child_in(fill, "island_area_min")
                        .and_then(|a| a.get(1)?.as_f64())
                        .unwrap_or(DEFAULT_ISLAND_AREA_MIN_MM2)
                        .max(0.0);
                    let area_nm2 = (area_mm2 * 1e12).round() as u128;
                    island_removal = IslandRemoval::MinArea(area_nm2);
                }
                other => {
                    warnings.push(format!(
                        "{zone_desc} has unrecognized island_removal_mode {other:?}; defaulting to always"
                    ));
                }
            }
        }
        if min_resolved_spokes.is_none() {
            min_resolved_spokes = parse_min_spokes(fill, "fill ", warnings);
        }
    }

    ZonePourRules {
        clearance_mm,
        priority,
        pad_connection,
        min_thickness_mm,
        thermal_gap_mm,
        thermal_bridge_width_mm,
        island_removal,
        min_resolved_spokes,
    }
}

pub(super) fn parse_zone_connect_override(
    parent: &[SExpr<'_>],
    context: &str,
    warnings: &mut Vec<String>,
) -> Option<PadConnection> {
    let expr = find_child_in(parent, "zone_connect")?;
    match expr.get(1).and_then(SExpr::as_i64) {
        Some(-1) => None,
        Some(0) => Some(PadConnection::None),
        Some(1) => Some(PadConnection::Thermal),
        Some(2) => Some(PadConnection::Solid),
        Some(3) => Some(PadConnection::ThruHoleOnly),
        other => {
            warnings.push(format!(
                "{context} has unrecognized zone_connect value {other:?}; ignoring override"
            ));
            None
        }
    }
}

pub(super) struct RawFilledZone {
    pub(super) net: NetId,
    pub(super) layer: LayerId,
    pub(super) kind: pcb_core::FilledZoneKind,
    pub(super) clearance_mm: Option<f64>,
    pub(super) polys: Vec<Vec<(f64, f64)>>,
}

pub(super) fn parse_copper_layers(
    root: &SExpr<'_>,
    warnings: &mut Vec<String>,
) -> (Vec<Layer>, HashMap<String, LayerId>) {
    let mut raw_copper: Vec<(u32, String, LayerRole)> = Vec::new();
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
            let role = match layer_type {
                "signal" => Some(LayerRole::Signal),
                "power" => Some(LayerRole::Power),
                "mixed" => Some(LayerRole::Mixed),
                "jumper" => Some(LayerRole::Jumper),
                _ => None,
            };
            if let Some(r) = role {
                raw_copper.push((k_id, name.to_string(), r));
            } else if name.ends_with(".Cu") {
                if !layer_type.is_empty() {
                    warnings.push(format!(
                        "copper layer '{name}' has unrecognized role '{layer_type}'; defaulting to signal"
                    ));
                }
                raw_copper.push((k_id, name.to_string(), LayerRole::Signal));
            }
        }
    }

    if raw_copper.is_empty() {
        warnings.push("no copper layers found in (layers ...); defaulting to F.Cu/B.Cu".into());
        raw_copper.push((0, "F.Cu".into(), LayerRole::Signal));
        raw_copper.push((31, "B.Cu".into(), LayerRole::Signal));
    }

    // Order canonically: F.Cu first, then inner layers sorted by KiCad layer id, then B.Cu last.
    raw_copper.sort_by_key(|(k_id, name, _)| {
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
    for (idx, (_, name, role)) in raw_copper.into_iter().enumerate() {
        let lid = LayerId(idx as u8);
        map.insert(name.clone(), lid);
        layers.push(Layer::with_role(lid, name, role));
    }
    (layers, map)
}

/// Parse `(general (thickness <mm>))` and `(setup (stackup ...))` copper + inter-layer
/// dielectric thicknesses (ignoring outer solder mask, silkscreen, and paste).
pub(super) fn parse_stackup_thicknesses(
    root: &SExpr<'_>,
    layers: &mut [Layer],
    layer_map: &HashMap<String, LayerId>,
) -> (Vec<Nm>, Option<Nm>) {
    let board_thickness = root
        .find_child("general")
        .and_then(|g| find_child_in(g, "thickness"))
        .and_then(|t| t.get(1)?.as_f64())
        .map(Nm::from_mm)
        .filter(|&t| t > Nm::ZERO);

    let Some(setup) = root.find_child("setup") else {
        return (Vec::new(), board_thickness);
    };
    let Some(stackup) = find_child_in(setup, "stackup") else {
        return (Vec::new(), board_thickness);
    };

    let mut seen_first_copper = false;
    let mut dielectric_acc: i64 = 0;
    let mut dielectrics: Vec<Nm> = Vec::new();

    for layer_expr in children_in(stackup, "layer") {
        let Some(name) = layer_expr.get(1).and_then(SExpr::as_atom) else {
            continue;
        };
        let layer_type = find_child_in(layer_expr, "type")
            .and_then(|t| t.get(1)?.as_atom())
            .unwrap_or("");
        // Sum all `(thickness <mm>)` children (KiCad dielectric layers can have multiple sublayers).
        let mut thickness_nm: i64 = 0;
        let mut has_thickness = false;
        for t_expr in children_in(layer_expr, "thickness") {
            if let Some(v) = t_expr.get(1).and_then(SExpr::as_f64)
                && v.is_finite()
                && v >= 0.0
            {
                thickness_nm = thickness_nm.saturating_add(Nm::from_mm(v).0);
                has_thickness = true;
            }
        }

        if let Some(&lid) = layer_map.get(name) {
            if let Some(layer) = layers.iter_mut().find(|l| l.id == lid)
                && has_thickness
                && thickness_nm > 0
            {
                layer.thickness = Some(Nm(thickness_nm));
            }
            if seen_first_copper {
                dielectrics.push(Nm(dielectric_acc));
                dielectric_acc = 0;
            } else {
                seen_first_copper = true;
            }
        } else if seen_first_copper {
            // Ignore outer mask/silk/paste if somehow placed after copper; accumulate core/prepreg/dielectric.
            let lower_type = layer_type.to_ascii_lowercase();
            let is_outer_non_dielectric = lower_type.contains("mask")
                || lower_type.contains("silk")
                || lower_type.contains("paste");
            if !is_outer_non_dielectric && has_thickness {
                dielectric_acc = dielectric_acc.saturating_add(thickness_nm);
            }
        }
    }

    let expected = layers.len().saturating_sub(1);
    if layers.len() >= 2 && dielectrics.len() == expected {
        (dielectrics, board_thickness)
    } else {
        (Vec::new(), board_thickness)
    }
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

pub(super) fn parse_zone_layers(
    zone: &[SExpr<'_>],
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

pub(super) fn parse_via_layers(
    via: &[SExpr<'_>],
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

pub(super) fn extract_footprint_ref(fp: &[SExpr<'_>], index: usize) -> String {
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

/// Parse a positive local `(clearance <mm>)` override on a footprint or pad.
///
/// In KiCad, `(clearance 0)` (or omitted) means "inherit from parent footprint / netclass",
/// and non-positive or non-finite values are ignored.
pub(super) fn parse_clearance_override(expr: &[SExpr<'_>]) -> Option<Nm> {
    let val_mm = find_child_in(expr, "clearance")?.get(1)?.as_f64()?;
    let nm = Nm::from_mm(val_mm);
    (nm > Nm::ZERO).then_some(nm)
}

pub(super) fn parse_footprint_dnp_or_board_only(fp: &[SExpr<'_>]) -> bool {
    if let Some(attr) = find_child_in(fp, "attr")
        && attr
            .iter()
            .skip(1)
            .filter_map(SExpr::as_atom)
            .any(|tok| matches!(tok, "dnp" | "board_only"))
    {
        return true;
    }
    if let Some(dnp) = find_child_in(fp, "dnp")
        && dnp.get(1).and_then(SExpr::as_atom) == Some("yes")
    {
        return true;
    }
    false
}

pub(super) fn parse_via_protection_tokens(
    node: &[SExpr<'_>],
    tenting_none_means_untented: bool,
) -> RawViaProtectionOverride {
    let mut ov = RawViaProtectionOverride::default();
    if let Some(tenting) = find_child_in(node, "tenting") {
        let front_node = find_child_in(tenting, "front");
        let back_node = find_child_in(tenting, "back");
        if front_node.is_some() || back_node.is_some() {
            if let Some(val) = front_node
                .and_then(|n| n.get(1)?.as_atom())
                .and_then(parse_yes_no)
            {
                ov.tented_front = Some(val);
            }
            if let Some(val) = back_node
                .and_then(|n| n.get(1)?.as_atom())
                .and_then(parse_yes_no)
            {
                ov.tented_back = Some(val);
            }
        } else {
            let atoms: Vec<&str> = tenting.iter().skip(1).filter_map(SExpr::as_atom).collect();
            if atoms.contains(&"none") {
                if tenting_none_means_untented {
                    ov.tented_front = Some(false);
                    ov.tented_back = Some(false);
                }
            } else if atoms.contains(&"front") || atoms.contains(&"back") {
                ov.tented_front = Some(atoms.contains(&"front"));
                ov.tented_back = Some(atoms.contains(&"back"));
            }
        }
    }
    if let Some(val) = find_child_in(node, "filling")
        .and_then(|n| n.get(1)?.as_atom())
        .and_then(parse_yes_no)
    {
        ov.filled = Some(val);
    }
    if let Some(val) = find_child_in(node, "capping")
        .and_then(|n| n.get(1)?.as_atom())
        .and_then(parse_yes_no)
    {
        ov.capped = Some(val);
    }
    ov
}

pub(super) fn parse_via_protection_override(via: &[SExpr<'_>]) -> RawViaProtectionOverride {
    // In KiCad 10, `(via ... (tenting none))` means "inherit board default".
    parse_via_protection_tokens(via, false)
}

pub(super) fn parse_yes_no(atom: &str) -> Option<bool> {
    match atom {
        "yes" | "true" => Some(true),
        "no" | "false" => Some(false),
        _ => None,
    }
}

fn parse_pad_property(pad: &[SExpr<'_>]) -> PadProperty {
    let Some(prop) = find_child_in(pad, "property").and_then(|p| p.get(1)?.as_atom()) else {
        return PadProperty::None;
    };
    match prop {
        "pad_prop_heatsink" => PadProperty::Heatsink,
        "pad_prop_bga" => PadProperty::Bga,
        "pad_prop_testpoint" => PadProperty::TestPoint,
        "pad_prop_fiducial_glob" | "pad_prop_fiducial_loc" => PadProperty::Fiducial,
        "pad_prop_castellated" => PadProperty::Castellated,
        "pad_prop_mechanical" => PadProperty::Mechanical,
        "pad_prop_pressfit" => PadProperty::Pressfit,
        _ => PadProperty::None,
    }
}

fn parse_pad_mask_sides(layers_names: &[&str]) -> PadMaskSides {
    let front = layers_names
        .iter()
        .any(|&l| matches!(l, "F.Mask" | "*.Mask" | "F&B.Mask"));
    let back = layers_names
        .iter()
        .any(|&l| matches!(l, "B.Mask" | "*.Mask" | "F&B.Mask"));
    PadMaskSides { front, back }
}

pub(super) struct FootprintContext<'a> {
    pub(super) refdes: &'a str,
    pub(super) dnp_or_board_only: bool,
    pub(super) pose: (f64, f64, f64),
    pub(super) zone_connect: Option<PadConnection>,
    pub(super) clearance: Option<Nm>,
}

pub(super) fn parse_raw_pad(
    pad: &[SExpr<'_>],
    fp: &FootprintContext<'_>,
    collector: &mut RawBoardCollector<'_>,
) -> Option<RawPad> {
    let refdes = fp.refdes;
    let fp_dnp_or_board_only = fp.dnp_or_board_only;
    let fp_pose = fp.pose;
    let fp_zone_connect = fp.zone_connect;
    let fp_clearance = fp.clearance;
    let layer_map = &collector.layer_map;
    let total_layers = collector.layers.len();
    let net_registry = &mut collector.net_registry;
    let arc_tol = collector.arc_tol;
    let arc_cap_hits = &mut collector.arc_cap_hits;
    let pad_warnings = &mut collector.pad_warnings;
    let warnings = &mut collector.warnings;
    let pad_num = pad.get(1).and_then(SExpr::as_atom).unwrap_or("");
    let pad_type = pad.get(2).and_then(SExpr::as_atom).unwrap_or("smd");
    let shape_str = pad.get(3).and_then(SExpr::as_atom).unwrap_or("rect");

    let (lx, ly, abs_rot_deg) = parse_at_opt_rot(find_child_in(pad, "at"))?;
    let (fx, fy, frot) = fp_pose;
    let pos = transform_fp_point(fx, fy, frot, lx, ly);
    let rotation_mdeg = ((abs_rot_deg * 1000.0).round() as i32).rem_euclid(360_000);

    let (w_mm, h_mm) = parse_xy(find_child_in(pad, "size"))?;
    let (parsed_drill, drill_offset) = parse_pad_drill(find_child_in(pad, "drill"));
    // KiCad encodes `(offset ox oy)` inside `(drill ...)` (and defensively check pad-level).
    // KiCad pad-local Y is +Y down; flip Y into canonical math (+Y up) coordinates: `(+ox, -oy)`.
    let copper_offset = drill_offset
        .or_else(|| parse_xy(find_child_in(pad, "offset")))
        .map(|(ox, oy)| Point::nm(Nm::from_mm(ox).0, -Nm::from_mm(oy).0))
        .unwrap_or(Point::ORIGIN);
    // Positive pad-level `(clearance X)` overrides footprint-level `(clearance X)`.
    let clearance = parse_clearance_override(pad).or(fp_clearance);

    let layers_names: Vec<&str> = find_child_in(pad, "layers")
        .map(|l| l.iter().skip(1).filter_map(SExpr::as_atom).collect())
        .unwrap_or_default();
    let property = parse_pad_property(pad);
    let mask_layers = parse_pad_mask_sides(&layers_names);
    let identity = Some(PadIdentity {
        refdes: refdes.to_string(),
        number: pad_num.to_string(),
        dnp_or_board_only: fp_dnp_or_board_only,
    });

    // Non-plated through-holes (mounting holes and NPTH oval slots) have no copper, but
    // their drill hole acts as an all-layer mechanical obstacle (honoring local clearance
    // overrides and, for NPTH oval slots, board edge_clearance via Signed Board Margin).
    if pad_type == "np_thru_hole" {
        let drill_shape = parsed_drill.unwrap_or_else(|| {
            if shape_str == "oval" && (w_mm - h_mm).abs() >= 1e-6 {
                DrillShape::Oval {
                    width: Nm::from_mm(w_mm),
                    height: Nm::from_mm(h_mm),
                }
            } else {
                DrillShape::Circle(Nm::from_mm(w_mm.max(h_mm)))
            }
        });
        if !drill_shape.is_positive() {
            return None;
        }
        let name = if pad_num.is_empty() {
            format!("{refdes}.NPTH")
        } else {
            format!("{refdes}.{pad_num}")
        };
        let npth_rot = if drill_shape.is_oval() {
            rotation_mdeg
        } else {
            0
        };
        return Some(RawPad {
            name,
            identity,
            property,
            mask_layers,
            pos,
            copper_offset: Point::ORIGIN,
            shape: drill_shape.as_pad_shape(),
            rotation_mdeg: npth_rot,
            layers: LayerSet::All,
            net: None,
            drill: Some(drill_shape),
            is_plated_tht: false,
            zone_connect: None,
            clearance,
            die_length: Nm::ZERO,
            remove_unused_layers: false,
            keep_end_layers: false,
            teardrops_enabled: false,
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
        "trapezoid" => {
            let (dx_mm, dy_mm) = parse_xy(find_child_in(pad, "rect_delta")).unwrap_or((0.0, 0.0));
            if let Some(poly) = build_trapezoid_pad_polygon(w_mm, h_mm, dx_mm, dy_mm) {
                PadShape::Polygons(vec![poly])
            } else {
                PadShape::Rect {
                    width: Nm::from_mm(w_mm),
                    height: Nm::from_mm(h_mm),
                }
            }
        }
        "custom" => {
            if let Some(polys) = build_custom_pad_polygons(pad, w_mm, h_mm, arc_tol, arc_cap_hits) {
                PadShape::Polygons(polys)
            } else {
                if *pad_warnings < MAX_PAD_WARNINGS {
                    *pad_warnings += 1;
                    warnings.push(format!(
                        "approximated 'custom' pad {refdes}.{pad_num} as bounding rect"
                    ));
                }
                PadShape::Rect {
                    width: Nm::from_mm(w_mm),
                    height: Nm::from_mm(h_mm),
                }
            }
        }
        other => {
            if *pad_warnings < MAX_PAD_WARNINGS {
                *pad_warnings += 1;
                warnings.push(format!(
                    "approximated '{other}' pad {refdes}.{pad_num} as bounding rect"
                ));
            }
            PadShape::Rect {
                width: Nm::from_mm(w_mm),
                height: Nm::from_mm(h_mm),
            }
        }
    };

    let drill = if pad_type == "thru_hole" {
        parsed_drill.filter(|d| d.is_positive())
    } else {
        None
    };
    let is_plated_tht = drill.is_some();

    let name = if pad_num.is_empty() {
        refdes.to_string()
    } else {
        format!("{refdes}.{pad_num}")
    };

    // Pad-level `(zone_connect N)` overrides footprint-level `(zone_connect N)`.
    let pad_zone_connect = parse_zone_connect_override(pad, &format!("pad '{name}'"), warnings);
    let zone_connect = pad_zone_connect.or(fp_zone_connect);

    // Emit a non-fatal warning for unsupported per-pad thermal relief overrides.
    if (find_child_in(pad, "thermal_gap").is_some()
        || find_child_in(pad, "thermal_bridge_width").is_some()
        || find_child_in(pad, "thermal_bridge_angle").is_some())
        && *pad_warnings < MAX_PAD_WARNINGS
    {
        *pad_warnings += 1;
        warnings.push(format!(
            "pad '{name}' has unsupported per-pad thermal relief override; using zone settings"
        ));
    }

    let remove_unused_layers = parse_kicad_bool_flag(pad, "remove_unused_layers").unwrap_or(false);
    let keep_end_layers = parse_kicad_bool_flag(pad, "keep_end_layers").unwrap_or(false);
    let teardrops_enabled = find_child_in(pad, "teardrops")
        .and_then(|td| parse_kicad_bool_flag(td, "enabled"))
        .unwrap_or(false);
    let die_length = find_child_in(pad, "die_length")
        .and_then(|dl| dl.get(1)?.as_f64())
        .filter(|v| v.is_finite() && *v > 0.0)
        .map(Nm::from_mm)
        .unwrap_or(Nm::ZERO);

    Some(RawPad {
        name,
        identity,
        property,
        mask_layers,
        pos,
        copper_offset,
        shape,
        rotation_mdeg,
        layers,
        net,
        drill,
        is_plated_tht,
        zone_connect,
        clearance,
        die_length,
        remove_unused_layers,
        keep_end_layers,
        teardrops_enabled,
    })
}

fn parse_pad_drill(drill_expr: Option<&[SExpr<'_>]>) -> (Option<DrillShape>, Option<(f64, f64)>) {
    let Some(list) = drill_expr else {
        return (None, None);
    };
    let offset = parse_xy(find_child_in(list, "offset"));
    let Some(first) = list.get(1) else {
        return (None, offset);
    };
    let shape = if first.as_atom() == Some("oval") {
        let a = list.get(2).and_then(SExpr::as_f64);
        let b = list.get(3).and_then(SExpr::as_f64);
        match (a, b) {
            (Some(w), Some(h)) if (w - h).abs() >= 1e-6 => Some(DrillShape::Oval {
                width: Nm::from_mm(w),
                height: Nm::from_mm(h),
            }),
            (Some(d), _) => Some(DrillShape::Circle(Nm::from_mm(d))),
            _ => None,
        }
    } else {
        first.as_f64().map(|d| DrillShape::Circle(Nm::from_mm(d)))
    };
    (shape, offset)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sexpr::parse_sexpr;

    fn with_list<T>(src: &str, f: impl FnOnce(&[SExpr<'_>]) -> T) -> T {
        let expr = parse_sexpr(src).expect("valid sexpr");
        f(expr.as_list().expect("expected list"))
    }

    #[test]
    fn net_registry_declared_and_ad_hoc_resolution() {
        let mut reg = NetRegistry::new(&[]);
        // k_num == 0 with non-empty name is ignored; k_num != 0 with empty name is ignored.
        reg.register_declared(0, "UNCONNECTED");
        reg.register_declared(1, "");
        reg.register_declared(2, "VCC");
        let (nets, _, enc) = reg.into_parts();
        assert_eq!(nets.len(), 1);
        assert_eq!(nets[0].name, "VCC");
        assert!(
            matches!(enc, KicadNetEncoding::IntegerIds(ref m) if m.len() == 1 && m.get("VCC") == Some(&2))
        );

        // Ad-hoc (net 5 "AD_HOC") records integer id; (net 6 "") does not record empty key.
        let mut reg2 = NetRegistry::new(&[]);
        assert!(with_list(r#"(net 5 "AD_HOC")"#, |e| reg2.resolve_expr(Some(e))).is_some());
        assert!(with_list(r#"(net 6 "")"#, |e| reg2.resolve_expr(Some(e))).is_none());
        let (_, _, enc2) = reg2.into_parts();
        match enc2 {
            KicadNetEncoding::IntegerIds(map) => {
                assert_eq!(map.get("AD_HOC"), Some(&5));
                assert!(!map.contains_key(""));
            }
            KicadNetEncoding::ByName => panic!("expected IntegerIds"),
        }
    }

    #[test]
    fn via_protection_override_resolve_and_token_parsing() {
        let base = ViaProtection::default();
        assert_eq!(RawViaProtectionOverride::default().resolve(base), None);
        assert_eq!(
            RawViaProtectionOverride {
                capped: Some(true),
                ..Default::default()
            }
            .resolve(base),
            Some(ViaProtection {
                capped: true,
                ..base
            })
        );
        assert_eq!(
            RawViaProtectionOverride {
                filled: Some(true),
                ..Default::default()
            }
            .resolve(base),
            Some(ViaProtection {
                filled: true,
                ..base
            })
        );

        let ov_f = with_list("(via (tenting (front yes)))", |n| {
            parse_via_protection_tokens(n, false)
        });
        assert_eq!(ov_f.tented_front, Some(true));
        assert_eq!(ov_f.tented_back, None);

        let ov_b = with_list("(via (tenting (back no)))", |n| {
            parse_via_protection_tokens(n, false)
        });
        assert_eq!(ov_b.tented_front, None);
        assert_eq!(ov_b.tented_back, Some(false));

        let ov_ff = with_list("(via (tenting front))", |n| {
            parse_via_protection_tokens(n, false)
        });
        assert_eq!(ov_ff.tented_front, Some(true));
        assert_eq!(ov_ff.tented_back, Some(false));

        let ov_fb = with_list("(via (tenting back))", |n| {
            parse_via_protection_tokens(n, false)
        });
        assert_eq!(ov_fb.tented_front, Some(false));
        assert_eq!(ov_fb.tented_back, Some(true));
    }

    #[test]
    fn parse_clearance_dnp_pad_properties_and_drill_variants() {
        assert_eq!(
            with_list("(pad (clearance 0.2))", parse_clearance_override),
            Some(Nm::from_mm(0.2))
        );
        assert_eq!(
            with_list("(pad (clearance 0))", parse_clearance_override),
            None
        );
        assert_eq!(
            with_list("(pad (clearance -0.1))", parse_clearance_override),
            None
        );
        assert_eq!(
            with_list("(pad (clearance 1e-12))", parse_clearance_override),
            None
        );
        assert_eq!(
            with_list("(pad (clearance inf))", parse_clearance_override),
            None
        );

        assert!(with_list(
            "(footprint (dnp yes))",
            parse_footprint_dnp_or_board_only
        ));
        assert!(!with_list(
            "(footprint (dnp no))",
            parse_footprint_dnp_or_board_only
        ));

        assert_eq!(
            with_list(
                "(pad (property pad_prop_fiducial_glob))",
                parse_pad_property
            ),
            PadProperty::Fiducial
        );
        assert_eq!(
            with_list("(pad (property pad_prop_fiducial_loc))", parse_pad_property),
            PadProperty::Fiducial
        );
        assert_eq!(
            with_list("(pad (property pad_prop_castellated))", parse_pad_property),
            PadProperty::Castellated
        );
        assert_eq!(
            with_list("(pad (property pad_prop_mechanical))", parse_pad_property),
            PadProperty::Mechanical
        );
        assert_eq!(
            with_list("(pad (property pad_prop_pressfit))", parse_pad_property),
            PadProperty::Pressfit
        );

        // parse_pad_drill: oval with w != h, oval with w == h -> Circle, oval with single dim -> Circle.
        assert_eq!(
            with_list("(drill oval 2.0 1.0)", |l| parse_pad_drill(Some(l)).0),
            Some(DrillShape::Oval {
                width: Nm::from_mm(2.0),
                height: Nm::from_mm(1.0),
            })
        );
        assert_eq!(
            with_list("(drill oval 1.5 1.5)", |l| parse_pad_drill(Some(l)).0),
            Some(DrillShape::Circle(Nm::from_mm(1.5)))
        );
        assert_eq!(
            with_list("(drill oval 1.2)", |l| parse_pad_drill(Some(l)).0),
            Some(DrillShape::Circle(Nm::from_mm(1.2)))
        );
    }

    #[test]
    fn parse_raw_pad_npth_fallback_nonfinite_offset_and_custom_warning_cap() {
        let mut layer_map = HashMap::new();
        layer_map.insert("F.Cu".to_string(), LayerId(0));
        let layers = vec![Layer::new(LayerId(0), "F.Cu")];
        let mut collector =
            RawBoardCollector::new(layers, layer_map, NetRegistry::new(&[]), 0.05, Vec::new());
        let fp_u1 = FootprintContext {
            refdes: "U1",
            dnp_or_board_only: false,
            pose: (0.0, 0.0, 0.0),
            zone_connect: None,
            clearance: None,
        };
        let fp_h1 = FootprintContext {
            refdes: "H1",
            ..fp_u1
        };
        let fp_u2 = FootprintContext {
            refdes: "U2",
            ..fp_u1
        };

        // Non-finite offset (inf, 1.0) and (1.0, NaN) must fall back to Point::ORIGIN.
        let rp_inf = with_list(
            r#"(pad "1" smd rect (at 0 0) (size 1 1) (offset inf 1.0) (layers "F.Cu"))"#,
            |p| parse_raw_pad(p, &fp_u1, &mut collector),
        )
        .expect("pad should parse");
        assert_eq!(rp_inf.copper_offset, Point::ORIGIN);

        let rp_nan = with_list(
            r#"(pad "2" smd rect (at 0 0) (size 1 1) (offset 1.0 NaN) (layers "F.Cu"))"#,
            |p| parse_raw_pad(p, &fp_u1, &mut collector),
        )
        .expect("pad should parse");
        assert_eq!(rp_nan.copper_offset, Point::ORIGIN);

        // NPTH without (drill ...): oval w!=h -> Oval, oval w==h -> Circle, rect w!=h -> Circle.
        for (src, expected) in [
            (
                r#"(pad "" np_thru_hole oval (at 0 0) (size 2.0 1.0) (layers "*.Cu"))"#,
                DrillShape::Oval {
                    width: Nm::from_mm(2.0),
                    height: Nm::from_mm(1.0),
                },
            ),
            (
                r#"(pad "" np_thru_hole oval (at 0 0) (size 2.0 2.0) (layers "*.Cu"))"#,
                DrillShape::Circle(Nm::from_mm(2.0)),
            ),
            (
                r#"(pad "" np_thru_hole rect (at 0 0) (size 2.0 1.0) (layers "*.Cu"))"#,
                DrillShape::Circle(Nm::from_mm(2.0)),
            ),
        ] {
            let rp = with_list(src, |expr| parse_raw_pad(expr, &fp_h1, &mut collector))
                .expect("npth should parse");
            assert_eq!(rp.drill, Some(expected));
        }

        // Custom pad fallback warning cap: 18 degenerate custom pads -> exactly MAX_PAD_WARNINGS (16).
        with_list(
            r#"(pad "1" smd custom (at 0 0) (size 0 0) (layers "F.Cu") (primitives))"#,
            |custom_expr| {
                for _ in 0..(MAX_PAD_WARNINGS + 2) {
                    let rp = parse_raw_pad(custom_expr, &fp_u2, &mut collector)
                        .expect("custom pad should fall back to rect");
                    assert!(matches!(rp.shape, PadShape::Rect { .. }));
                }
            },
        );
        assert_eq!(collector.pad_warnings, MAX_PAD_WARNINGS);
        assert_eq!(collector.warnings.len(), MAX_PAD_WARNINGS);
    }
}
