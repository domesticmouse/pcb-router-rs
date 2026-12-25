use std::collections::{HashMap, HashSet};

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
    min_via_annular_width: Option<f64>,
    #[serde(default)]
    min_copper_edge_clearance: Option<f64>,
    #[serde(default)]
    allow_blind_buried_vias: Option<bool>,
}

#[derive(Debug, Default, Deserialize)]
struct KicadProNetSettings {
    #[serde(default)]
    classes: Option<Vec<KicadProNetClass>>,
    #[serde(default)]
    netclass_assignments: Option<HashMap<String, Option<KicadProNetclassAssignment>>>,
    #[serde(default)]
    netclass_patterns: Option<Vec<KicadProNetclassPattern>>,
}

#[derive(Debug, Default, Deserialize)]
struct KicadProNetClass {
    #[serde(default)]
    name: Option<String>,
    #[serde(default)]
    priority: Option<i64>,
    #[serde(default)]
    track_width: Option<f64>,
    #[serde(default)]
    clearance: Option<f64>,
    #[serde(default)]
    via_diameter: Option<f64>,
    #[serde(default)]
    via_drill: Option<f64>,
    #[serde(default)]
    nets: Option<Vec<String>>,
}

#[derive(Debug, Default, Deserialize)]
struct KicadProNetclassPattern {
    #[serde(default)]
    pattern: Option<String>,
    #[serde(default)]
    netclass: Option<String>,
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
        if overrides.min_trace_width.is_none()
            && let Some(min_w) = rules.min_trace_width
            && min_w > w
        {
            rules.min_trace_width = Some(w);
        }
        has_override = true;
    }
    if let Some(c) = overrides.clearance {
        rules.clearance = c;
        if overrides.min_clearance.is_none()
            && let Some(min_c) = rules.min_clearance
            && min_c > c
        {
            rules.min_clearance = Some(c);
        }
        has_override = true;
    }
    if let Some(vd) = overrides.via_diameter {
        rules.via_diameter = vd;
        if overrides.min_via_diameter.is_none()
            && let Some(min_vd) = rules.min_via_diameter
            && min_vd > vd
        {
            rules.min_via_diameter = Some(vd);
        }
        has_override = true;
    }
    if let Some(vdr) = overrides.via_drill {
        rules.via_drill = vdr;
        if overrides.min_via_drill.is_none()
            && let Some(min_vdr) = rules.min_via_drill
            && min_vdr > vdr
        {
            rules.min_via_drill = Some(vdr);
        }
        has_override = true;
    }
    if let Some(ec) = overrides.edge_clearance {
        rules.edge_clearance = ec;
        has_override = true;
    }
    if let Some(min_w) = overrides.min_trace_width {
        rules.min_trace_width = Some(min_w);
        if rules.trace_width < min_w {
            rules.trace_width = min_w;
        }
        has_override = true;
    }
    if let Some(min_c) = overrides.min_clearance {
        rules.min_clearance = Some(min_c);
        if rules.clearance < min_c {
            rules.clearance = min_c;
        }
        has_override = true;
    }
    if let Some(min_vd) = overrides.min_via_diameter {
        rules.min_via_diameter = Some(min_vd);
        if rules.via_diameter < min_vd {
            rules.via_diameter = min_vd;
        }
        has_override = true;
    }
    if let Some(min_vdr) = overrides.min_via_drill {
        rules.min_via_drill = Some(min_vdr);
        if rules.via_drill < min_vdr {
            rules.via_drill = min_vdr;
        }
        has_override = true;
    }
    if let Some(min_ar) = overrides.min_via_annular_ring {
        rules.min_via_annular_ring = Some(min_ar);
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
        if let Some(min_vdr) = rules.min_via_drill
            && min_vdr > rules.via_drill
        {
            rules.min_via_drill = Some(rules.via_drill);
        }
    }
    if let (Some(min_vd), Some(min_vdr)) = (rules.min_via_diameter, rules.min_via_drill)
        && min_vdr >= min_vd
    {
        rules.min_via_drill = Some(Nm((min_vd.0 / 2).max(10_000)));
    }
    // Clamp imported annular ring floor if target via overrides narrowed the target annular ring.
    if (overrides.via_diameter.is_some() || overrides.via_drill.is_some())
        && overrides.min_via_annular_ring.is_none()
        && let Some(min_ar) = rules.min_via_annular_ring
    {
        let target_ar = Nm((rules.via_diameter.0 - rules.via_drill.0) / 2);
        if min_ar > target_ar {
            rules.min_via_annular_ring = Some(target_ar);
        }
    }

    (rules, source)
}

#[derive(Clone, Debug)]
struct ParsedNetClass {
    priority: i64,
    track_width: Option<Nm>,
    clearance: Option<Nm>,
}

fn apply_kicad_pro_rules(
    pro: &KicadPro,
    rules: &mut DesignRules,
    nets: &mut [Net],
    _net_name_map: &HashMap<String, NetId>,
) -> bool {
    let mut applied = false;

    // 1. `board.design_settings.rules` -> hard DRC Floors (+ edge_clearance + KiCad 6.0 via flag).
    if let Some(dr) = pro
        .board
        .as_ref()
        .and_then(|b| b.design_settings.as_ref())
        .and_then(|ds| ds.rules.as_ref())
    {
        if let Some(v) = dr.min_track_width
            && v >= 0.0
        {
            rules.min_trace_width = Some(Nm::from_mm(v));
            applied = true;
        }
        if let Some(v) = dr.min_clearance
            && v >= 0.0
        {
            rules.min_clearance = Some(Nm::from_mm(v));
            applied = true;
        }
        if let Some(v) = dr.min_via_diameter
            && v > 0.0
        {
            rules.min_via_diameter = Some(Nm::from_mm(v));
            applied = true;
        }
        if let Some(v) = dr.min_through_hole_diameter
            && v > 0.0
        {
            rules.min_via_drill = Some(Nm::from_mm(v));
            applied = true;
        }
        if let Some(v) = dr.min_via_annular_width
            && v >= 0.0
        {
            rules.min_via_annular_ring = Some(Nm::from_mm(v));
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
        }
    }

    // 2. Read netclasses (`Default` + named classes) with explicit presence tracking
    //    so larger `Default` values are never clamped down to `DesignRules::default()`.
    let mut named_classes: HashMap<String, ParsedNetClass> = HashMap::new();
    let mut kicad6_net_classes: HashMap<String, Vec<String>> = HashMap::new();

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
                    rules.trace_width = w;
                    applied = true;
                }
                if let Some(c) = clr {
                    rules.clearance = c;
                    applied = true;
                }
                if let Some(d) = vd {
                    rules.via_diameter = d;
                    applied = true;
                }
                if let Some(dr) = vdr {
                    rules.via_drill = dr;
                    applied = true;
                }
            } else {
                named_classes.insert(
                    name.to_string(),
                    ParsedNetClass {
                        priority: cls.priority.unwrap_or(i64::MAX),
                        track_width: tw,
                        clearance: clr,
                    },
                );
                if let Some(class_nets) = &cls.nets {
                    for net_name in class_nets {
                        kicad6_net_classes
                            .entry(net_name.clone())
                            .or_default()
                            .push(name.to_string());
                    }
                }
            }
        }
    }

    // Ensure Routing Targets satisfy any explicit DRC Floors (e.g. `max(min_clearance, Default.clearance)`).
    if let Some(min_w) = rules.min_trace_width
        && rules.trace_width < min_w
    {
        rules.trace_width = min_w;
    }
    if let Some(min_c) = rules.min_clearance
        && rules.clearance < min_c
    {
        rules.clearance = min_c;
    }
    if let Some(min_vd) = rules.min_via_diameter
        && rules.via_diameter < min_vd
    {
        rules.via_diameter = min_vd;
    }
    if let Some(min_vdr) = rules.min_via_drill
        && rules.via_drill < min_vdr
    {
        rules.via_drill = min_vdr;
    }
    if let Some(min_ar) = rules.min_via_annular_ring {
        let min_diam_for_annular = Nm(rules.via_drill.0 + 2 * min_ar.0);
        if rules.via_diameter < min_diam_for_annular {
            rules.via_diameter = min_diam_for_annular;
        }
    }

    // 3. Resolve composite effective netclass per net across:
    //    - KiCad 6 `classes[].nets`
    //    - KiCad 7-10 `netclass_patterns` (glob/wildcard matching)
    //    - KiCad 8-10 `netclass_assignments` (string or array of strings)
    //    Sorted by ascending `priority` (lower integer = higher priority, name tie-break),
    //    with `"Default"` fallback per unset field (`None`).
    let assignments = pro
        .net_settings
        .as_ref()
        .and_then(|ns| ns.netclass_assignments.as_ref());
    let patterns = pro
        .net_settings
        .as_ref()
        .and_then(|ns| ns.netclass_patterns.as_deref());

    if !named_classes.is_empty() {
        let mut matched: Vec<(&str, &ParsedNetClass)> = Vec::new();
        let mut seen: HashSet<&str> = HashSet::new();

        for net in nets.iter_mut() {
            matched.clear();
            seen.clear();

            if let Some(k6_classes) = kicad6_net_classes.get(&net.name) {
                for cname in k6_classes {
                    if let Some((k, cls)) = named_classes.get_key_value(cname.as_str())
                        && seen.insert(k.as_str())
                    {
                        matched.push((k.as_str(), cls));
                    }
                }
            }

            if let Some(assign_map) = assignments
                && let Some(Some(assign)) = assign_map.get(&net.name)
            {
                match assign {
                    KicadProNetclassAssignment::Single(cname) => {
                        if let Some((k, cls)) = named_classes.get_key_value(cname.as_str())
                            && seen.insert(k.as_str())
                        {
                            matched.push((k.as_str(), cls));
                        }
                    }
                    KicadProNetclassAssignment::Multiple(cnames) => {
                        for cname in cnames {
                            if let Some((k, cls)) = named_classes.get_key_value(cname.as_str())
                                && seen.insert(k.as_str())
                            {
                                matched.push((k.as_str(), cls));
                            }
                        }
                    }
                }
            }

            if let Some(pats) = patterns {
                for pat in pats {
                    if let (Some(pattern_str), Some(cname)) =
                        (pat.pattern.as_deref(), pat.netclass.as_deref())
                        && glob_match(pattern_str, &net.name)
                        && let Some((k, cls)) = named_classes.get_key_value(cname)
                        && seen.insert(k.as_str())
                    {
                        matched.push((k.as_str(), cls));
                    }
                }
            }

            if !matched.is_empty() {
                matched.sort_by(|(name_a, cls_a), (name_b, cls_b)| {
                    cls_a
                        .priority
                        .cmp(&cls_b.priority)
                        .then_with(|| name_a.cmp(name_b))
                });
                let mut eff_tw = None;
                let mut eff_clr = None;
                for &(_, cls) in &matched {
                    if eff_tw.is_none() {
                        eff_tw = cls.track_width;
                    }
                    if eff_clr.is_none() {
                        eff_clr = cls.clearance;
                    }
                }
                net.trace_width = eff_tw;
                net.clearance = eff_clr;
            }
        }
    }

    applied
}

/// Match a KiCad `netclass_patterns` wildcard pattern (`*` = 0+ chars, `?` = 1 char).
fn glob_match(pattern: &str, text: &str) -> bool {
    let p: Vec<char> = pattern.chars().collect();
    let t: Vec<char> = text.chars().collect();
    let (mut pi, mut ti) = (0, 0);
    let mut star_pi: Option<usize> = None;
    let mut star_ti = 0;

    while ti < t.len() {
        if pi < p.len() && (p[pi] == '?' || p[pi] == t[ti]) {
            pi += 1;
            ti += 1;
        } else if pi < p.len() && p[pi] == '*' {
            star_pi = Some(pi);
            star_ti = ti;
            pi += 1;
        } else if let Some(sp) = star_pi {
            pi = sp + 1;
            star_ti += 1;
            ti = star_ti;
        } else {
            return false;
        }
    }
    while pi < p.len() && p[pi] == '*' {
        pi += 1;
    }
    pi == p.len()
}
