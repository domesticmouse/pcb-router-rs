use std::collections::{HashMap, HashSet};

use pcb_core::{Layer, LayerId, LayerSet, Net, NetId, Nm, PadShape};

use crate::sexpr::{SExpr, children_in, find_child_in};

use super::geometry::{parse_at_opt_rot, parse_pts_mm, parse_xy, transform_fp_point};

pub(super) struct NetRegistry<'a> {
    ignored: HashSet<&'a str>,
    nets: Vec<Net>,
    id_map: HashMap<u32, NetId>,
    name_map: HashMap<String, NetId>,
}

impl<'a> NetRegistry<'a> {
    pub(super) fn new(ignore_nets: &'a [String]) -> Self {
        Self {
            ignored: ignore_nets.iter().map(String::as_str).collect(),
            nets: Vec::new(),
            id_map: HashMap::new(),
            name_map: HashMap::new(),
        }
    }

    pub(super) fn register_declared(&mut self, k_num: u32, name: &str) {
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
    pub(super) fn resolve_expr(&mut self, net_expr: Option<&[SExpr<'_>]>) -> Option<NetId> {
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

    pub(super) fn into_parts(self) -> (Vec<Net>, HashMap<String, NetId>) {
        (self.nets, self.name_map)
    }
}

pub(super) fn is_teardrop_zone(zone: &[SExpr<'_>]) -> bool {
    find_child_in(zone, "attr")
        .and_then(|attr| find_child_in(attr, "teardrop"))
        .is_some()
}

pub(super) fn parse_keepout_zone(
    zone: &[SExpr<'_>],
    fallback_name: String,
    layer_map: &HashMap<String, LayerId>,
    total_layers: usize,
    arc_tol: f64,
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
    let pts = parse_pts_mm(pts_expr, arc_tol);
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
    pub(super) pos: (f64, f64),
    pub(super) shape: PadShape,
    pub(super) rotation_mdeg: i32,
    pub(super) layers: LayerSet,
    pub(super) net: Option<NetId>,
    pub(super) drill: Option<Nm>,
    pub(super) is_plated_tht: bool,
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

pub(super) fn parse_raw_pad(
    pad: &[SExpr<'_>],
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
            is_plated_tht: false,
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
    let is_plated_tht = drill.is_some();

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
        is_plated_tht,
    })
}

fn parse_pad_drill_mm(drill_expr: Option<&[SExpr<'_>]>) -> Option<f64> {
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
