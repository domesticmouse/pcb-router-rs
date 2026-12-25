use std::collections::HashMap;

use pcb_core::{DesignRules, Layer, Net, NetId, Nm, Track, Via};
use serde::Deserialize;

use crate::sexpr::{SExpr, find_child_in};

use super::{DesignRulesOverride, RuleSource};

#[derive(Debug, Default, Deserialize)]
struct KicadPro {
    #[serde(default)]
    board: Option<KicadProBoard>,
    #[serde(default)]
    net_settings: Option<KicadProNetSettings>,
}

#[derive(Debug, Default, Deserialize)]
struct KicadProBoard {
    #[serde(default)]
    design_settings: Option<KicadProDesignSettings>,
}

#[derive(Debug, Default, Deserialize)]
struct KicadProDesignSettings {
    #[serde(default)]
    rules: Option<KicadProRules>,
}

#[derive(Debug, Default, Deserialize)]
struct KicadProRules {
    #[serde(default)]
    min_track_width: Option<f64>,
    #[serde(default)]
    min_clearance: Option<f64>,
    #[serde(default)]
    min_via_diameter: Option<f64>,
    #[serde(default)]
    min_through_hole_diameter: Option<f64>,
    #[serde(default)]
    min_copper_edge_clearance: Option<f64>,
    #[serde(default)]
    allow_blind_buried_vias: Option<bool>,
    #[serde(default)]
    allow_blind_vias: Option<bool>,
    #[serde(default)]
    allow_buried_vias: Option<bool>,
}

#[derive(Debug, Default, Deserialize)]
struct KicadProNetSettings {
    #[serde(default)]
    classes: Option<Vec<KicadProNetClass>>,
    #[serde(default)]
    netclass_assignments: Option<HashMap<String, Option<KicadProNetclassAssignment>>>,
}

#[derive(Debug, Default, Deserialize)]
struct KicadProNetClass {
    #[serde(default)]
    name: Option<String>,
    #[serde(default)]
    track_width: Option<f64>,
    #[serde(default)]
    clearance: Option<f64>,
    #[serde(default)]
    via_diameter: Option<f64>,
    #[serde(default)]
    via_drill: Option<f64>,
}

#[derive(Debug, Deserialize)]
#[serde(untagged)]
enum KicadProNetclassAssignment {
    Single(String),
    Multiple(Vec<String>),
}

#[expect(clippy::too_many_arguments)]
pub(super) fn resolve_design_rules(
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
        match serde_json::from_str::<KicadPro>(pro_str) {
            Ok(pro) => {
                if apply_kicad_pro_rules(&pro, &mut rules, nets, net_name_map) {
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
    pro: &KicadPro,
    rules: &mut DesignRules,
    nets: &mut [Net],
    net_name_map: &HashMap<String, NetId>,
) -> bool {
    let mut applied = false;

    if let Some(dr) = pro
        .board
        .as_ref()
        .and_then(|b| b.design_settings.as_ref())
        .and_then(|ds| ds.rules.as_ref())
    {
        if let Some(v) = dr.min_track_width
            && v > 0.0
        {
            rules.trace_width = Nm::from_mm(v);
            applied = true;
        }
        if let Some(v) = dr.min_clearance
            && v >= 0.0
        {
            rules.clearance = Nm::from_mm(v);
            applied = true;
        }
        if let Some(v) = dr.min_via_diameter
            && v > 0.0
        {
            rules.via_diameter = Nm::from_mm(v);
            applied = true;
        }
        if let Some(v) = dr.min_through_hole_diameter
            && v > 0.0
        {
            rules.via_drill = Nm::from_mm(v);
            applied = true;
        }
        if let Some(v) = dr.min_copper_edge_clearance
            && v >= 0.0
        {
            rules.edge_clearance = Nm::from_mm(v);
            applied = true;
        }
        if let Some(allow) = dr.allow_blind_buried_vias {
            rules.allow_blind_buried_vias = allow;
            applied = true;
        } else {
            let allow_blind = dr.allow_blind_vias;
            let allow_buried = dr.allow_buried_vias;
            if allow_blind.is_some() || allow_buried.is_some() {
                rules.allow_blind_buried_vias =
                    allow_blind.unwrap_or(false) || allow_buried.unwrap_or(false);
                applied = true;
            }
        }
    }

    // Read netclasses (`Default` + named classes).
    let mut class_rules: HashMap<String, (Option<Nm>, Option<Nm>)> = HashMap::new();
    if let Some(classes) = pro
        .net_settings
        .as_ref()
        .and_then(|ns| ns.classes.as_deref())
    {
        for cls in classes {
            let Some(name) = cls.name.as_deref() else {
                continue;
            };
            let tw = cls.track_width.filter(|&v| v > 0.0).map(Nm::from_mm);
            let clr = cls.clearance.filter(|&v| v >= 0.0).map(Nm::from_mm);
            let vd = cls.via_diameter.filter(|&v| v > 0.0).map(Nm::from_mm);
            let vdr = cls.via_drill.filter(|&v| v > 0.0).map(Nm::from_mm);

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
    if let Some(assignments) = pro
        .net_settings
        .as_ref()
        .and_then(|ns| ns.netclass_assignments.as_ref())
    {
        for (net_name, class_val) in assignments {
            let class_name = match class_val.as_ref() {
                Some(KicadProNetclassAssignment::Single(s)) => Some(s.as_str()),
                Some(KicadProNetclassAssignment::Multiple(arr)) => arr.first().map(String::as_str),
                None => None,
            };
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
