use std::collections::{HashMap, HashSet};

use pcb_core::{
    DesignRules, DiffPair, DiffPairGapRule, DiffPairId, DiffPairUncoupledRule, Layer, LayerId,
    LayerSet, LengthRule, MeanderCornerStyle, MeanderProfile, Net, NetId, Nm, RuleSeverity,
    SkewRule, SkewScope, Track, Via, ViaKind, ViaProtection,
};
use serde::Deserialize;

use crate::sexpr::{SExpr, find_child_in};

use super::dru::{DruEvalContext, apply_kicad_dru_rules, match_dp_suffix};
use super::elements::{parse_via_protection_tokens, parse_yes_no};
use super::{DesignRulesOverride, RuleSource, layer_list_to_set};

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
    #[serde(default)]
    tuning_pattern_settings: Option<KicadProTuningPatternSettings>,
    #[serde(default)]
    rule_severities: Option<KicadProRuleSeverities>,
}

#[derive(Debug, Default, Deserialize)]
struct KicadProTuningPatternSettings {
    #[serde(default)]
    single_track_defaults: Option<KicadProMeanderProfile>,
    #[serde(default)]
    diff_pair_defaults: Option<KicadProMeanderProfile>,
    #[serde(default)]
    diff_pair_skew_defaults: Option<KicadProMeanderProfile>,
}

#[derive(Debug, Default, Deserialize)]
struct KicadProMeanderProfile {
    #[serde(default)]
    min_amplitude: Option<f64>,
    #[serde(default)]
    max_amplitude: Option<f64>,
    #[serde(default)]
    spacing: Option<f64>,
    #[serde(default)]
    corner_style: Option<i32>,
    #[serde(default)]
    corner_radius_percentage: Option<i32>,
    #[serde(default)]
    single_sided: Option<bool>,
}

#[derive(Debug, Default, Deserialize)]
struct KicadProRuleSeverities {
    #[serde(default)]
    diff_pair_gap_out_of_range: Option<String>,
    #[serde(default)]
    diff_pair_uncoupled_length_too_long: Option<String>,
    #[serde(default)]
    length_out_of_range: Option<String>,
    #[serde(default)]
    skew_out_of_range: Option<String>,
}

/// Resolved board-level default DRC severities for diff-pair, length, and skew rules
/// (imported from `.kicad_pro` `rule_severities`, defaulting to [`RuleSeverity::Error`]).
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub(super) struct RuleSeverities {
    pub(super) diff_pair_gap_out_of_range: RuleSeverity,
    pub(super) diff_pair_uncoupled_length_too_long: RuleSeverity,
    pub(super) length_out_of_range: RuleSeverity,
    pub(super) skew_out_of_range: RuleSeverity,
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
    min_hole_clearance: Option<f64>,
    #[serde(default)]
    min_hole_to_hole: Option<f64>,
    #[serde(default)]
    min_copper_edge_clearance: Option<f64>,
    #[serde(default)]
    allow_blind_buried_vias: Option<bool>,
    #[serde(default)]
    allow_microvias: Option<bool>,
    #[serde(default)]
    min_microvia_diameter: Option<f64>,
    #[serde(default)]
    min_microvia_drill: Option<f64>,
    #[serde(default)]
    min_resolved_spokes: Option<i64>,
    #[serde(default)]
    use_height_for_length_calcs: Option<bool>,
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
    diff_pair_width: Option<f64>,
    #[serde(default)]
    diff_pair_gap: Option<f64>,
    #[serde(default)]
    diff_pair_via_gap: Option<f64>,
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

pub(super) struct RuleResolutionInput<'a> {
    pub(super) root: &'a SExpr<'a>,
    pub(super) kicad_pro_json: Option<&'a str>,
    pub(super) kicad_dru_src: Option<&'a str>,
    pub(super) overrides: &'a DesignRulesOverride,
    pub(super) layers: &'a [Layer],
    pub(super) tracks: &'a [Track],
    pub(super) vias: &'a [Via],
    pub(super) net_name_map: &'a HashMap<String, NetId>,
}

pub(super) struct ResolvedRuleSet {
    pub(super) rules: DesignRules,
    pub(super) source: RuleSource,
    pub(super) diff_pairs: Vec<DiffPair>,
    pub(super) length_rules: Vec<LengthRule>,
    pub(super) skew_rules: Vec<SkewRule>,
}

#[derive(Copy, Clone, Debug, Default)]
struct NetDiffPairTargets {
    diff_pair_width: Option<Nm>,
    diff_pair_gap: Option<Nm>,
    diff_pair_via_gap: Option<Nm>,
}

#[derive(Default)]
struct ProDiffPairContext {
    default_dp: NetDiffPairTargets,
    per_net_dp: HashMap<NetId, NetDiffPairTargets>,
    net_classes: HashMap<NetId, Vec<String>>,
    effective_class_name: HashMap<NetId, String>,
    severities: RuleSeverities,
}

pub(super) fn resolve_design_rules(
    input: &RuleResolutionInput<'_>,
    nets: &mut [Net],
    warnings: &mut Vec<String>,
) -> ResolvedRuleSet {
    let RuleResolutionInput {
        root,
        kicad_pro_json,
        kicad_dru_src,
        overrides,
        layers,
        tracks,
        vias,
        net_name_map,
    } = *input;
    let mut rules = DesignRules::default();
    let mut source = RuleSource::Default;
    let mut setup_set_blind_buried = false;
    let mut setup_set_microvias = false;
    let mut pro_set_microvias = false;
    let mut pro_dp_ctx = ProDiffPairContext::default();

    // 1. Legacy .kicad_pcb `(setup ...)` block.
    if let Some(setup) = root.find_child("setup") {
        let mut found_any = false;
        if let Some(v) = find_child_in(setup, "trace_min")
            .and_then(|x| x.get(1)?.as_f64())
            .map(Nm::from_mm)
            .filter(|&w| w > Nm::ZERO)
        {
            rules.trace_width = v;
            found_any = true;
        }
        if let Some(v) = find_child_in(setup, "via_min_size")
            .and_then(|x| x.get(1)?.as_f64())
            .map(Nm::from_mm)
            .filter(|&d| d > Nm::ZERO)
        {
            rules.via_diameter = v;
            found_any = true;
        }
        if let Some(v) = find_child_in(setup, "via_min_drill")
            .and_then(|x| x.get(1)?.as_f64())
            .map(Nm::from_mm)
            .filter(|&d| d > Nm::ZERO)
        {
            rules.via_drill = v;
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
        if let Some(flag) = find_child_in(setup, "uvias_allowed")
            .or_else(|| find_child_in(setup, "allow_microvias"))
            .and_then(|x| x.get(1)?.as_atom())
        {
            match flag {
                "yes" => {
                    rules.allow_microvias = true;
                    found_any = true;
                    setup_set_microvias = true;
                }
                "no" => {
                    rules.allow_microvias = false;
                    found_any = true;
                    setup_set_microvias = true;
                }
                _ => {}
            }
        }
        if let Some(v) = find_child_in(setup, "uvia_min_size")
            .and_then(|x| x.get(1)?.as_f64())
            .map(Nm::from_mm)
            .filter(|&d| d > Nm::ZERO)
        {
            rules.min_microvia_diameter = Some(v);
            found_any = true;
        }
        if let Some(v) = find_child_in(setup, "uvia_min_drill")
            .and_then(|x| x.get(1)?.as_f64())
            .map(Nm::from_mm)
            .filter(|&d| d > Nm::ZERO)
        {
            rules.min_microvia_drill = Some(v);
            found_any = true;
        }
        if found_any {
            source = RuleSource::KicadPcbSetup;
        }
        rules.via_protection = parse_setup_via_protection(setup);
    }

    // 2. Sibling `.kicad_pro` JSON rules & netclasses (KiCad 6-10 canonical location).
    if let Some(pro_str) = kicad_pro_json {
        match serde_json::from_str::<KicadPro>(pro_str) {
            Ok(pro) => {
                if pro
                    .board
                    .as_ref()
                    .and_then(|b| b.design_settings.as_ref())
                    .and_then(|ds| ds.rules.as_ref())
                    .and_then(|r| r.allow_microvias)
                    .is_some()
                {
                    pro_set_microvias = true;
                }
                if apply_kicad_pro_rules(&pro, &mut rules, nets, &mut pro_dp_ctx) {
                    source = RuleSource::KicadPro;
                }
            }
            Err(err) => warnings.push(format!("failed to parse sibling .kicad_pro: {err}")),
        }
    }

    // KiCad 7-10 removed `allow_microvias` from `.kicad_pro` and permits microvias unless
    // disallowed by `.kicad_dru`. When neither `(setup ...)` nor `.kicad_pro` explicitly set
    // `allow_microvias` and imported copper contains `(via micro ...)`, enable microvias.
    if !setup_set_microvias
        && !pro_set_microvias
        && !rules.allow_microvias
        && vias.iter().any(|v| v.kind == ViaKind::Micro)
    {
        rules.allow_microvias = true;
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
            .filter(|v| v.kind == ViaKind::Standard)
            .map(|v| v.diameter)
            .filter(|d| d.0 > 50_000)
            .min()
            && min_vd < rules.via_diameter
        {
            rules.via_diameter = min_vd;
            inferred = true;
        }
        if let Some(min_vdr) = vias
            .iter()
            .filter(|v| v.kind == ViaKind::Standard)
            .map(|v| v.drill)
            .filter(|d| d.0 > 20_000)
            .min()
            && min_vdr < rules.via_drill
        {
            rules.via_drill = min_vdr;
            inferred = true;
        }
        if !setup_set_blind_buried
            && !rules.allow_blind_buried_vias
            && let (Some(top), Some(bottom)) =
                (layers.first().map(|l| l.id), layers.last().map(|l| l.id))
            && vias
                .iter()
                .any(|v| v.kind == ViaKind::Standard && !v.is_through(top, bottom))
        {
            rules.allow_blind_buried_vias = true;
            inferred = true;
        }
        if let Some(min_mvd) = vias
            .iter()
            .filter(|v| v.kind == ViaKind::Micro)
            .map(|v| v.diameter)
            .filter(|d| d.0 > 20_000)
            .min()
            && min_mvd < rules.effective_min_microvia_diameter()
        {
            rules.min_microvia_diameter = Some(min_mvd);
            inferred = true;
        }
        if let Some(min_mvdr) = vias
            .iter()
            .filter(|v| v.kind == ViaKind::Micro)
            .map(|v| v.drill)
            .filter(|d| d.0 > 10_000)
            .min()
            && min_mvdr < rules.effective_min_microvia_drill()
        {
            rules.min_microvia_drill = Some(min_mvdr);
            inferred = true;
        }
        if inferred {
            source = RuleSource::InferredFromCopper;
        }
    }

    // 4. Explicit user overrides (e.g., from manifest.json).
    let mut has_override = false;
    apply_target_and_floor(
        overrides.trace_width,
        overrides.min_trace_width,
        &mut rules.trace_width,
        &mut rules.min_trace_width,
        &mut has_override,
    );
    apply_target_and_floor(
        overrides.clearance,
        overrides.min_clearance,
        &mut rules.clearance,
        &mut rules.min_clearance,
        &mut has_override,
    );
    apply_target_and_floor(
        overrides.via_diameter,
        overrides.min_via_diameter,
        &mut rules.via_diameter,
        &mut rules.min_via_diameter,
        &mut has_override,
    );
    apply_target_and_floor(
        overrides.via_drill,
        overrides.min_via_drill,
        &mut rules.via_drill,
        &mut rules.min_via_drill,
        &mut has_override,
    );
    if let Some(ec) = overrides.edge_clearance {
        rules.edge_clearance = ec;
        has_override = true;
    }
    if let Some(min_ar) = overrides.min_via_annular_ring {
        rules.min_via_annular_ring = Some(min_ar);
        if overrides.via_diameter.is_none() {
            let min_diam = Nm(rules.via_drill.0 + 2 * min_ar.0);
            rules.via_diameter = rules.via_diameter.max(min_diam);
        }
        has_override = true;
    }
    if let Some(min_hc) = overrides.min_hole_clearance {
        rules.min_hole_clearance = Some(min_hc);
        has_override = true;
    }
    if let Some(min_h2h) = overrides.min_hole_to_hole {
        rules.min_hole_to_hole = Some(min_h2h);
        has_override = true;
    }
    if let Some(vip) = overrides.via_in_pad {
        rules.via_in_pad = vip;
        has_override = true;
    }
    if let Some(abb) = overrides.allow_blind_buried_vias {
        rules.allow_blind_buried_vias = abb;
        has_override = true;
    }
    if let Some(amv) = overrides.allow_microvias {
        rules.allow_microvias = amv;
        has_override = true;
    }
    if let Some(mvd) = overrides.min_microvia_diameter {
        rules.min_microvia_diameter = Some(mvd);
        has_override = true;
    }
    if let Some(mvdr) = overrides.min_microvia_drill {
        rules.min_microvia_drill = Some(mvdr);
        has_override = true;
    }
    if let Some(mrs) = overrides.min_resolved_spokes {
        rules.min_resolved_spokes = Some(mrs);
        has_override = true;
    }
    if let Some(uh) = overrides.use_height_for_length_calcs {
        rules.use_height_for_length_calcs = uh;
        has_override = true;
    }

    // Ensure any `.kicad_pro` per-net targets remain >= an overridden board DRC floor.
    if let Some(board_floor) = rules.min_trace_width {
        for net in nets.iter_mut() {
            if net.min_trace_width.is_none()
                && let Some(w) = &mut net.trace_width
            {
                *w = (*w).max(board_floor);
            }
        }
    }

    // Per-net overrides merged field-by-field on top of `.kicad_pro` netclasses.
    for (net_name, net_ov) in &overrides.nets {
        let Some(net) = net_name_map
            .get(net_name.as_str())
            .and_then(|id| id.0.checked_sub(1))
            .and_then(|idx| nets.get_mut(idx as usize))
        else {
            warnings.push(format!(
                "per-net rule override references unknown net '{net_name}'"
            ));
            continue;
        };
        apply_net_target_and_floor(
            net_ov.trace_width,
            net_ov.min_trace_width,
            rules.trace_width,
            rules.min_trace_width,
            &mut net.trace_width,
            &mut net.min_trace_width,
            &mut has_override,
        );
        if let Some(c) = net_ov.clearance {
            net.clearance = Some(c);
            has_override = true;
        }
        if let Some(vd) = net_ov.via_diameter {
            net.via_diameter = Some(vd);
            has_override = true;
        }
        if let Some(vdr) = net_ov.via_drill {
            net.via_drill = Some(vdr);
            has_override = true;
        }
    }

    if has_override {
        source = RuleSource::Override;
    }

    // Keep via drill strictly smaller than via diameter (both targets and effective floors)
    // so Board::validate() always passes on real-world boards.
    if rules.via_drill >= rules.via_diameter {
        rules.via_drill = fallback_via_drill(rules.via_diameter);
        if let Some(min_vdr) = rules.min_via_drill {
            rules.min_via_drill = Some(min_vdr.min(rules.via_drill));
        }
    }
    let eff_min_vd = rules.effective_min_via_diameter();
    if rules.effective_min_via_drill() >= eff_min_vd {
        rules.min_via_drill = Some(fallback_via_drill(eff_min_vd));
    }
    let eff_min_mvd = rules.effective_min_microvia_diameter();
    if rules.effective_min_microvia_drill() >= eff_min_mvd {
        rules.min_microvia_drill = Some(fallback_via_drill(eff_min_mvd));
    }
    // Clamp imported annular ring floor if target via overrides narrowed the target annular ring.
    if (overrides.via_diameter.is_some() || overrides.via_drill.is_some())
        && overrides.min_via_annular_ring.is_none()
        && let Some(min_ar) = rules.min_via_annular_ring
    {
        let target_ar = Nm((rules.via_diameter.0 - rules.via_drill.0) / 2);
        rules.min_via_annular_ring = Some(min_ar.min(target_ar));
    }

    // Clamp positive per-net via targets against finalized board DRC Floors (handling partial
    // overrides and any board-level floor/target overrides) so Board::validate() passes.
    for net in nets.iter_mut() {
        clamp_net_via_targets(net, &rules);
    }

    // 5. Auto-discover Differential Pairs via KiCad's exact MatchDpSuffix algorithm,
    //    merge explicit DesignRulesOverride::diff_pairs / ignore_diff_pairs, evaluate
    //    `.kicad_dru` custom rules (whole-constraint last-rule-wins), and finally overlay
    //    explicit DesignRulesOverride diff-pair / length / skew constraints.
    let mut diff_pairs =
        discover_and_merge_diff_pairs(nets, net_name_map, &rules, &pro_dp_ctx, overrides, warnings);
    let mut length_rules: Vec<LengthRule> = Vec::new();
    let mut skew_rules: Vec<SkewRule> = Vec::new();

    if let Some(dru_str) = kicad_dru_src {
        let eval_ctx = DruEvalContext {
            layers,
            nets,
            net_classes: &pro_dp_ctx.net_classes,
            effective_class_name: &pro_dp_ctx.effective_class_name,
            severities: pro_dp_ctx.severities,
        };
        apply_kicad_dru_rules(
            dru_str,
            &eval_ctx,
            &mut diff_pairs,
            &mut length_rules,
            &mut skew_rules,
            warnings,
        );
    }

    // Apply explicit DesignRulesOverride constraints on top of `.kicad_dru` (highest precedence).
    if apply_override_dp_length_skew(
        overrides,
        layers,
        net_name_map,
        &mut diff_pairs,
        &mut length_rules,
        &mut skew_rules,
        warnings,
    ) {
        source = RuleSource::Override;
    }

    // Finalize downward-only intra_pair_clearance and ensure positive routing targets on all pairs.
    finalize_diff_pair_clearances(nets, &rules, &mut diff_pairs);

    ResolvedRuleSet {
        rules,
        source,
        diff_pairs,
        length_rules,
        skew_rules,
    }
}

fn discover_and_merge_diff_pairs(
    nets: &[Net],
    net_name_map: &HashMap<String, NetId>,
    rules: &DesignRules,
    pro_dp_ctx: &ProDiffPairContext,
    overrides: &DesignRulesOverride,
    warnings: &mut Vec<String>,
) -> Vec<DiffPair> {
    let ignored: HashSet<&str> = overrides
        .ignore_diff_pairs
        .iter()
        .map(String::as_str)
        .collect();

    let mut pairs: Vec<DiffPair> = Vec::new();
    let mut claimed: HashSet<NetId> = HashSet::new();

    // 5a. Auto-discover pairs using KiCad's exact MatchDpSuffix reverse-scan algorithm.
    for net in nets {
        if claimed.contains(&net.id) {
            continue;
        }
        let Some((polarity, base_name, comp_name)) = match_dp_suffix(&net.name) else {
            continue;
        };
        if polarity != 1 {
            continue;
        }
        let Some(&neg_id) = net_name_map.get(comp_name.as_str()) else {
            continue;
        };
        if claimed.contains(&neg_id) {
            continue;
        }
        let trimmed_base = base_name.strip_suffix('_').unwrap_or(&base_name);
        if ignored.contains(base_name.as_str())
            || ignored.contains(trimmed_base)
            || ignored.contains(net.name.as_str())
            || ignored.contains(comp_name.as_str())
        {
            continue;
        }

        let pos_t = pro_dp_ctx
            .per_net_dp
            .get(&net.id)
            .copied()
            .unwrap_or_default();
        let neg_t = pro_dp_ctx
            .per_net_dp
            .get(&neg_id)
            .copied()
            .unwrap_or_default();
        let conflict =
            |a: Option<Nm>, b: Option<Nm>| matches!((a, b), (Some(x), Some(y)) if x != y);
        if conflict(pos_t.diff_pair_width, neg_t.diff_pair_width)
            || conflict(pos_t.diff_pair_gap, neg_t.diff_pair_gap)
            || conflict(pos_t.diff_pair_via_gap, neg_t.diff_pair_via_gap)
        {
            warnings.push(format!(
                "differential pair '{}' ({} / {}) has conflicting netclass diff_pair_* targets; using positive leg '{}' targets",
                base_name, net.name, comp_name, net.name
            ));
        }

        let (trace_width, coupled_gap, via_gap) =
            resolve_dp_targets(pos_t, neg_t, pro_dp_ctx.default_dp, rules);

        claimed.insert(net.id);
        claimed.insert(neg_id);
        pairs.push(DiffPair {
            id: DiffPairId(0),
            name: base_name,
            pos: net.id,
            neg: neg_id,
            trace_width,
            coupled_gap,
            via_gap,
            intra_pair_clearance: None,
            gap_rules: Vec::new(),
            uncoupled_rules: Vec::new(),
        });
    }

    // 5b. Merge explicit DesignRulesOverride::diff_pairs additively, replacing any
    //     auto-discovered pair touching either net.
    for ov in &overrides.diff_pairs {
        let Some(&pos_id) = net_name_map.get(ov.pos.as_str()) else {
            warnings.push(format!(
                "diff_pair override '{}' references unknown positive net '{}'",
                ov.name, ov.pos
            ));
            continue;
        };
        let Some(&neg_id) = net_name_map.get(ov.neg.as_str()) else {
            warnings.push(format!(
                "diff_pair override '{}' references unknown negative net '{}'",
                ov.name, ov.neg
            ));
            continue;
        };
        if pos_id == neg_id {
            warnings.push(format!(
                "diff_pair override '{}' has identical pos and neg net '{}'; skipping",
                ov.name, ov.pos
            ));
            continue;
        }
        // Remove any prior pair touching pos_id or neg_id.
        pairs.retain(|p| !p.contains_net(pos_id) && !p.contains_net(neg_id));

        let pos_t = pro_dp_ctx
            .per_net_dp
            .get(&pos_id)
            .copied()
            .unwrap_or_default();
        let neg_t = pro_dp_ctx
            .per_net_dp
            .get(&neg_id)
            .copied()
            .unwrap_or_default();
        let (base_w, base_gap, base_via_gap) =
            resolve_dp_targets(pos_t, neg_t, pro_dp_ctx.default_dp, rules);

        let trace_width = ov.trace_width.filter(|&v| v > Nm::ZERO).unwrap_or(base_w);
        let via_gap = ov.via_gap.filter(|&v| v > Nm::ZERO).unwrap_or(base_via_gap);

        pairs.push(DiffPair {
            id: DiffPairId(0),
            name: ov.name.clone(),
            pos: pos_id,
            neg: neg_id,
            trace_width,
            coupled_gap: base_gap,
            via_gap,
            intra_pair_clearance: None,
            gap_rules: Vec::new(),
            uncoupled_rules: Vec::new(),
        });
    }

    for (idx, dp) in pairs.iter_mut().enumerate() {
        dp.id = DiffPairId(idx as u32 + 1);
    }
    pairs
}

fn resolve_dp_targets(
    pos_t: NetDiffPairTargets,
    neg_t: NetDiffPairTargets,
    default_dp: NetDiffPairTargets,
    rules: &DesignRules,
) -> (Nm, Nm, Nm) {
    let min_tw = rules.min_trace_width.unwrap_or(Nm::ZERO);
    let min_clr = rules.min_clearance.unwrap_or(Nm::ZERO);

    let raw_w = pos_t
        .diff_pair_width
        .or(neg_t.diff_pair_width)
        .or(default_dp.diff_pair_width)
        .unwrap_or(rules.trace_width);
    let trace_width = raw_w.max(min_tw).max(Nm(1));

    let raw_gap = pos_t
        .diff_pair_gap
        .or(neg_t.diff_pair_gap)
        .or(default_dp.diff_pair_gap)
        .unwrap_or(rules.clearance);
    let coupled_gap = raw_gap.max(min_clr).max(Nm(1));

    let raw_via_gap = pos_t
        .diff_pair_via_gap
        .or(neg_t.diff_pair_via_gap)
        .or(default_dp.diff_pair_via_gap)
        .unwrap_or(coupled_gap);
    let via_gap = raw_via_gap.max(min_clr).max(Nm(1));

    (trace_width, coupled_gap, via_gap)
}

fn apply_override_dp_length_skew(
    overrides: &DesignRulesOverride,
    layers: &[Layer],
    net_name_map: &HashMap<String, NetId>,
    diff_pairs: &mut [DiffPair],
    length_rules: &mut Vec<LengthRule>,
    skew_rules: &mut Vec<SkewRule>,
    warnings: &mut Vec<String>,
) -> bool {
    let mut applied = !overrides.ignore_diff_pairs.is_empty();

    // Re-apply explicit diff_pair targets & hard constraints on top of `.kicad_dru`.
    for ov in &overrides.diff_pairs {
        let Some(&pos_id) = net_name_map.get(ov.pos.as_str()) else {
            continue;
        };
        let Some(dp) = diff_pairs.iter_mut().find(|p| p.pos == pos_id) else {
            continue;
        };
        applied = true;
        if let Some(g) = ov.coupled_gap.filter(|&v| v > Nm::ZERO) {
            dp.coupled_gap = g;
        }
        let sev = ov.severity.unwrap_or(RuleSeverity::Error);
        if ov.gap_min.is_some() || ov.gap_max.is_some() {
            dp.gap_rules.clear();
            dp.gap_rules.push(DiffPairGapRule {
                name: ov.name.clone(),
                layers: LayerSet::All,
                min: ov.gap_min,
                opt: ov.coupled_gap,
                max: ov.gap_max,
                severity: sev,
            });
        }
        if let Some(max_unc) = ov.max_uncoupled {
            dp.uncoupled_rules.clear();
            dp.uncoupled_rules.push(DiffPairUncoupledRule {
                name: ov.name.clone(),
                layers: LayerSet::All,
                max: max_unc,
                severity: sev,
            });
        }
    }

    // Explicit LengthRule overrides.
    for ov in &overrides.length_rules {
        let Some(layer_set) =
            resolve_override_layers(ov.layers.as_deref(), layers, &ov.name, warnings)
        else {
            continue;
        };
        let mut net_ids: Vec<NetId> = Vec::with_capacity(ov.nets.len());
        for net_name in &ov.nets {
            if let Some(&nid) = net_name_map.get(net_name.as_str()) {
                if !net_ids.contains(&nid) {
                    net_ids.push(nid);
                }
            } else {
                warnings.push(format!(
                    "length_rule override '{}' references unknown net '{net_name}'",
                    ov.name
                ));
            }
        }
        if net_ids.is_empty() {
            continue;
        }
        length_rules.push(LengthRule {
            name: ov.name.clone(),
            nets: net_ids,
            layers: layer_set,
            min: ov.min,
            opt: ov.opt,
            max: ov.max,
            severity: ov.severity.unwrap_or(RuleSeverity::Error),
        });
        applied = true;
    }

    // Explicit SkewRule overrides.
    for ov in &overrides.skew_rules {
        let Some(layer_set) =
            resolve_override_layers(ov.layers.as_deref(), layers, &ov.name, warnings)
        else {
            continue;
        };
        let scope = if let Some(dp_name) = &ov.diff_pair {
            let found = diff_pairs.iter().find(|dp| {
                dp.name == *dp_name || dp.name.strip_suffix('_') == Some(dp_name.as_str())
            });
            let Some(dp) = found else {
                warnings.push(format!(
                    "skew_rule override '{}' references unknown differential pair '{dp_name}'",
                    ov.name
                ));
                continue;
            };
            SkewScope::IntraPair(dp.id)
        } else {
            let mut net_ids: Vec<NetId> = Vec::with_capacity(ov.nets.len());
            for net_name in &ov.nets {
                if let Some(&nid) = net_name_map.get(net_name.as_str()) {
                    if !net_ids.contains(&nid) {
                        net_ids.push(nid);
                    }
                } else {
                    warnings.push(format!(
                        "skew_rule override '{}' references unknown net '{net_name}'",
                        ov.name
                    ));
                }
            }
            if net_ids.len() < 2 {
                warnings.push(format!(
                    "skew_rule override '{}' group has fewer than 2 valid nets; skipping",
                    ov.name
                ));
                continue;
            }
            SkewScope::Group(net_ids)
        };
        skew_rules.push(SkewRule {
            name: ov.name.clone(),
            scope,
            layers: layer_set,
            min: ov.min,
            opt: ov.opt,
            max: ov.max,
            severity: ov.severity.unwrap_or(RuleSeverity::Error),
        });
        applied = true;
    }

    applied
}

fn resolve_override_layers(
    names: Option<&[String]>,
    layers: &[Layer],
    rule_name: &str,
    warnings: &mut Vec<String>,
) -> Option<LayerSet> {
    let Some(list) = names else {
        return Some(LayerSet::All);
    };
    if list.is_empty() {
        return Some(LayerSet::All);
    }
    let mut matched: Vec<LayerId> = Vec::new();
    for spec in list {
        if spec == "*" || spec == "*.Cu" {
            return Some(LayerSet::All);
        }
        if let Some(layer) = layers.iter().find(|l| l.name == *spec) {
            if !matched.contains(&layer.id) {
                matched.push(layer.id);
            }
        } else {
            warnings.push(format!(
                "rule override '{rule_name}' references unknown copper layer '{spec}'"
            ));
        }
    }
    if matched.is_empty() {
        None
    } else {
        Some(layer_list_to_set(matched, layers.len()))
    }
}

fn finalize_diff_pair_clearances(nets: &[Net], rules: &DesignRules, diff_pairs: &mut [DiffPair]) {
    let floor = rules.effective_min_clearance();
    let net_clr = |id: NetId| -> Nm {
        nets.iter()
            .find(|n| n.id == id)
            .and_then(|n| n.clearance)
            .unwrap_or(rules.clearance)
    };
    for dp in diff_pairs.iter_mut() {
        let standard = floor.max(net_clr(dp.pos)).max(net_clr(dp.neg));
        if dp.coupled_gap < standard {
            dp.intra_pair_clearance = Some(dp.coupled_gap.max(floor));
        } else {
            dp.intra_pair_clearance = None;
        }
    }
}

/// Clamp positive per-net via targets against board via **DRC Floors** (`min_via_diameter`,
/// `min_via_drill`, `min_via_annular_ring`) and `eff_drill < eff_diam`, preserving non-positive
/// explicit overrides so `Board::validate()` can reject them.
fn clamp_net_via_targets(net: &mut Net, rules: &DesignRules) {
    if net.via_diameter.is_none() && net.via_drill.is_none() {
        return;
    }
    if net.via_diameter.is_some_and(|v| v <= Nm::ZERO)
        || net.via_drill.is_some_and(|v| v <= Nm::ZERO)
    {
        return;
    }
    let min_vd = rules.effective_min_via_diameter();
    let min_vdr = rules.effective_min_via_drill();
    let min_ar = rules.effective_min_via_annular_ring();

    if let Some(vdr) = &mut net.via_drill {
        *vdr = (*vdr).max(min_vdr);
    }
    if let Some(vd) = &mut net.via_diameter {
        *vd = (*vd).max(min_vd);
    }

    let eff_vdr = net.via_drill.unwrap_or(rules.via_drill);
    let eff_vd = net.via_diameter.unwrap_or(rules.via_diameter);
    let min_diam_for_drill = Nm(eff_vdr
        .0
        .saturating_add(2_i64.saturating_mul(min_ar.0))
        .max(eff_vdr.0.saturating_add(1)))
    .max(min_vd);
    if eff_vd < min_diam_for_drill {
        net.via_diameter = Some(min_diam_for_drill);
    }
}

/// Compute a fallback via drill strictly smaller than `diam` when `diam >= 2 nm`.
fn fallback_via_drill(diam: Nm) -> Nm {
    Nm((diam.0 / 2).max(1).min(diam.0.saturating_sub(1)))
}

/// Parse board-default [`ViaProtection`] from KiCad `(setup ...)`:
/// supports legacy `(pcbplotparams ... (viasonmask true|false))` (inverted: `true` = untented),
/// KiCad 9 flat `(tenting front back)` / `(tenting none)`, and KiCad 10 nested
/// `(tenting (front yes|no) (back yes|no))`, `(filling yes|no)`, `(capping yes|no)`.
fn parse_setup_via_protection(setup: &[SExpr<'_>]) -> ViaProtection {
    let mut base = ViaProtection::default();

    // 1. Legacy KiCad <= 8 `(pcbplotparams ... (viasonmask true|false))`.
    if let Some(plot) = find_child_in(setup, "pcbplotparams")
        && let Some(val) = find_child_in(plot, "viasonmask").and_then(|n| n.get(1)?.as_atom())
        && let Some(vias_on_mask) = parse_yes_no(val)
    {
        base.tented_front = !vias_on_mask;
        base.tented_back = !vias_on_mask;
    }

    // 2. KiCad 9/10 `(tenting ...)`, `(filling ...)`, `(capping ...)` directly under `(setup ...)`
    //    override legacy `viasonmask` (`(tenting none)` in board setup means untented).
    parse_via_protection_tokens(setup, true)
        .resolve(base)
        .unwrap_or(base)
}

fn apply_target_and_floor(
    target_ov: Option<Nm>,
    floor_ov: Option<Nm>,
    target: &mut Nm,
    floor: &mut Option<Nm>,
    has_override: &mut bool,
) {
    if let Some(t) = target_ov {
        *target = t;
        if floor_ov.is_none()
            && let Some(f) = *floor
        {
            *floor = Some(f.min(t));
        }
        *has_override = true;
    }
    if let Some(f) = floor_ov {
        *floor = Some(f);
        *target = (*target).max(f);
        *has_override = true;
    }
}

fn apply_net_target_and_floor(
    target_ov: Option<Nm>,
    floor_ov: Option<Nm>,
    board_target: Nm,
    board_floor: Option<Nm>,
    net_target: &mut Option<Nm>,
    net_floor: &mut Option<Nm>,
    has_override: &mut bool,
) {
    if let Some(t) = target_ov {
        *net_target = Some(t);
        if floor_ov.is_none() {
            if let Some(f) = *net_floor {
                *net_floor = Some(f.min(t));
            } else if let Some(bf) = board_floor
                && t < bf
            {
                *net_floor = Some(t);
            }
        }
        *has_override = true;
    }
    if let Some(f) = floor_ov {
        *net_floor = Some(f);
        let eff_target = net_target.unwrap_or(board_target);
        if f > eff_target {
            *net_target = Some(f);
        }
        *has_override = true;
    }
}

#[derive(Clone, Debug)]
struct ParsedNetClass {
    priority: i64,
    track_width: Option<Nm>,
    clearance: Option<Nm>,
    via_diameter: Option<Nm>,
    via_drill: Option<Nm>,
    diff_pair_width: Option<Nm>,
    diff_pair_gap: Option<Nm>,
    diff_pair_via_gap: Option<Nm>,
}

fn parse_pro_severity(s: Option<&str>) -> RuleSeverity {
    match s {
        Some("warning") => RuleSeverity::Warning,
        Some("ignore" | "exclusion") => RuleSeverity::Ignore,
        _ => RuleSeverity::Error,
    }
}

fn positive_mm(v: Option<f64>) -> Option<Nm> {
    v.filter(|v| v.is_finite() && *v > 0.0).map(Nm::from_mm)
}

fn apply_meander_profile(raw: &KicadProMeanderProfile, dst: &mut MeanderProfile) {
    if let Some(v) = positive_mm(raw.min_amplitude) {
        dst.min_amplitude = v;
    }
    if let Some(v) = positive_mm(raw.max_amplitude) {
        dst.max_amplitude = v;
    }
    if let Some(v) = positive_mm(raw.spacing) {
        dst.spacing = v;
    }
    if let Some(cs) = raw.corner_style {
        dst.corner_style = if cs == 0 {
            MeanderCornerStyle::Chamfer
        } else {
            MeanderCornerStyle::Round
        };
    }
    if let Some(pct) = raw.corner_radius_percentage {
        dst.corner_radius_pct = pct.clamp(0, 100) as u8;
    }
    if let Some(ss) = raw.single_sided {
        dst.single_sided = ss;
    }
}

fn apply_kicad_pro_rules(
    pro: &KicadPro,
    rules: &mut DesignRules,
    nets: &mut [Net],
    dp_ctx: &mut ProDiffPairContext,
) -> bool {
    let mut applied = false;

    // 1. `board.design_settings.rules` -> hard DRC Floors (+ edge_clearance + KiCad 6.0 via flag).
    if let Some(ds) = pro.board.as_ref().and_then(|b| b.design_settings.as_ref()) {
        if let Some(dr) = ds.rules.as_ref()
            && let Some(uh) = dr.use_height_for_length_calcs
        {
            rules.use_height_for_length_calcs = uh;
            applied = true;
        }
        if let Some(tps) = ds.tuning_pattern_settings.as_ref() {
            if let Some(p) = tps.single_track_defaults.as_ref() {
                apply_meander_profile(p, &mut rules.tuning_settings.single_track);
                applied = true;
            }
            if let Some(p) = tps.diff_pair_defaults.as_ref() {
                apply_meander_profile(p, &mut rules.tuning_settings.diff_pair);
                applied = true;
            }
            if let Some(p) = tps.diff_pair_skew_defaults.as_ref() {
                apply_meander_profile(p, &mut rules.tuning_settings.diff_pair_skew);
                applied = true;
            }
        }
        if let Some(rs) = ds.rule_severities.as_ref() {
            dp_ctx.severities.diff_pair_gap_out_of_range =
                parse_pro_severity(rs.diff_pair_gap_out_of_range.as_deref());
            dp_ctx.severities.diff_pair_uncoupled_length_too_long =
                parse_pro_severity(rs.diff_pair_uncoupled_length_too_long.as_deref());
            dp_ctx.severities.length_out_of_range =
                parse_pro_severity(rs.length_out_of_range.as_deref());
            dp_ctx.severities.skew_out_of_range =
                parse_pro_severity(rs.skew_out_of_range.as_deref());
        }
    }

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
        if let Some(v) = dr
            .min_via_diameter
            .map(Nm::from_mm)
            .filter(|&d| d > Nm::ZERO)
        {
            rules.min_via_diameter = Some(v);
            applied = true;
        }
        if let Some(v) = dr
            .min_through_hole_diameter
            .map(Nm::from_mm)
            .filter(|&d| d > Nm::ZERO)
        {
            rules.min_via_drill = Some(v);
            applied = true;
        }
        if let Some(v) = dr.min_via_annular_width
            && v >= 0.0
        {
            rules.min_via_annular_ring = Some(Nm::from_mm(v));
            applied = true;
        }
        if let Some(v) = dr.min_hole_clearance
            && v >= 0.0
        {
            rules.min_hole_clearance = Some(Nm::from_mm(v));
            applied = true;
        }
        if let Some(v) = dr.min_hole_to_hole
            && v >= 0.0
        {
            rules.min_hole_to_hole = Some(Nm::from_mm(v));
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
        if let Some(allow) = dr.allow_microvias {
            rules.allow_microvias = allow;
            applied = true;
        }
        if let Some(v) = dr
            .min_microvia_diameter
            .map(Nm::from_mm)
            .filter(|&d| d > Nm::ZERO)
        {
            rules.min_microvia_diameter = Some(v);
            applied = true;
        }
        if let Some(v) = dr
            .min_microvia_drill
            .map(Nm::from_mm)
            .filter(|&d| d > Nm::ZERO)
        {
            rules.min_microvia_drill = Some(v);
            applied = true;
        }
        if let Some(spokes) = dr.min_resolved_spokes.and_then(|v| u8::try_from(v).ok()) {
            rules.min_resolved_spokes = Some(spokes);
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
            let tw = cls.track_width.map(Nm::from_mm).filter(|&v| v > Nm::ZERO);
            let clr = cls.clearance.filter(|&v| v >= 0.0).map(Nm::from_mm);
            let vd = cls.via_diameter.map(Nm::from_mm).filter(|&v| v > Nm::ZERO);
            let vdr = cls.via_drill.map(Nm::from_mm).filter(|&v| v > Nm::ZERO);
            let dpw = cls
                .diff_pair_width
                .map(Nm::from_mm)
                .filter(|&v| v > Nm::ZERO);
            let dpg = cls.diff_pair_gap.map(Nm::from_mm).filter(|&v| v > Nm::ZERO);
            let dpvg = cls
                .diff_pair_via_gap
                .map(Nm::from_mm)
                .filter(|&v| v > Nm::ZERO);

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
                dp_ctx.default_dp.diff_pair_width = dpw;
                dp_ctx.default_dp.diff_pair_gap = dpg;
                dp_ctx.default_dp.diff_pair_via_gap = dpvg;
            } else {
                named_classes.insert(
                    name.to_string(),
                    ParsedNetClass {
                        priority: cls.priority.unwrap_or(i64::MAX),
                        track_width: tw,
                        clearance: clr,
                        via_diameter: vd,
                        via_drill: vdr,
                        diff_pair_width: dpw,
                        diff_pair_gap: dpg,
                        diff_pair_via_gap: dpvg,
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
    if let Some(min_w) = rules.min_trace_width {
        rules.trace_width = rules.trace_width.max(min_w);
    }
    if let Some(min_c) = rules.min_clearance {
        rules.clearance = rules.clearance.max(min_c);
    }
    if let Some(min_vd) = rules.min_via_diameter {
        rules.via_diameter = rules.via_diameter.max(min_vd);
    }
    if let Some(min_vdr) = rules.min_via_drill {
        rules.via_drill = rules.via_drill.max(min_vdr);
    }
    if let Some(min_ar) = rules.min_via_annular_ring {
        let min_diam_for_annular = Nm(rules.via_drill.0 + 2 * min_ar.0);
        rules.via_diameter = rules.via_diameter.max(min_diam_for_annular);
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
            let mut push_class = |cname: &str| {
                if let Some((k, cls)) = named_classes.get_key_value(cname)
                    && seen.insert(k.as_str())
                {
                    matched.push((k.as_str(), cls));
                }
            };

            if let Some(k6_classes) = kicad6_net_classes.get(&net.name) {
                for cname in k6_classes {
                    push_class(cname);
                }
            }

            if let Some(assign_map) = assignments
                && let Some(Some(assign)) = assign_map.get(&net.name)
            {
                match assign {
                    KicadProNetclassAssignment::Single(cname) => push_class(cname),
                    KicadProNetclassAssignment::Multiple(cnames) => {
                        for cname in cnames {
                            push_class(cname);
                        }
                    }
                }
            }

            if let Some(pats) = patterns {
                for pat in pats {
                    if let (Some(pattern_str), Some(cname)) =
                        (pat.pattern.as_deref(), pat.netclass.as_deref())
                        && glob_match(pattern_str, &net.name)
                    {
                        push_class(cname);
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
                let mut eff_vd = None;
                let mut eff_vdr = None;
                let mut eff_dpw = None;
                let mut eff_dpg = None;
                let mut eff_dpvg = None;
                let mut class_names: Vec<String> = Vec::with_capacity(matched.len());
                for &(cname, cls) in &matched {
                    class_names.push(cname.to_string());
                    if eff_tw.is_none() {
                        eff_tw = cls.track_width;
                    }
                    if eff_clr.is_none() {
                        eff_clr = cls.clearance;
                    }
                    if eff_vd.is_none() {
                        eff_vd = cls.via_diameter;
                    }
                    if eff_vdr.is_none() {
                        eff_vdr = cls.via_drill;
                    }
                    if eff_dpw.is_none() {
                        eff_dpw = cls.diff_pair_width;
                    }
                    if eff_dpg.is_none() {
                        eff_dpg = cls.diff_pair_gap;
                    }
                    if eff_dpvg.is_none() {
                        eff_dpvg = cls.diff_pair_via_gap;
                    }
                }
                net.trace_width = eff_tw.map(|w| rules.min_trace_width.map_or(w, |f| w.max(f)));
                net.clearance = eff_clr;
                net.via_diameter = eff_vd;
                net.via_drill = eff_vdr;
                if eff_dpw.is_some() || eff_dpg.is_some() || eff_dpvg.is_some() {
                    dp_ctx.per_net_dp.insert(
                        net.id,
                        NetDiffPairTargets {
                            diff_pair_width: eff_dpw,
                            diff_pair_gap: eff_dpg,
                            diff_pair_via_gap: eff_dpvg,
                        },
                    );
                }
                dp_ctx
                    .effective_class_name
                    .insert(net.id, class_names.join(","));
                dp_ctx.net_classes.insert(net.id, class_names);
                applied = true;
            }
        }
    }

    applied
}

/// Match a KiCad `netclass_patterns` / `.kicad_dru` wildcard pattern (`*` = 0+ chars, `?` = 1 char)
/// without heap allocation.
pub(super) fn glob_match(pattern: &str, text: &str) -> bool {
    let mut p = pattern.chars();
    let mut t = text.chars();
    let mut star: Option<(std::str::Chars<'_>, std::str::Chars<'_>)> = None;

    loop {
        let t_prev = t.clone();
        let Some(tc) = t.next() else {
            break;
        };
        let mut p_next = p.clone();
        match p_next.next() {
            Some('*') => {
                star = Some((p_next.clone(), t_prev.clone()));
                p = p_next;
                t = t_prev;
            }
            Some(pc) if pc == '?' || pc == tc => {
                p = p_next;
            }
            _ => {
                if let Some((star_p, mut star_t)) = star.clone()
                    && star_t.next().is_some()
                {
                    star = Some((star_p.clone(), star_t.clone()));
                    p = star_p;
                    t = star_t;
                } else {
                    return false;
                }
            }
        }
    }
    p.all(|c| c == '*')
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn apply_net_target_and_floor_lowers_existing_net_floor_when_only_target_lowered() {
        let mut net_target = Some(Nm::from_mm(0.5));
        let mut net_floor = Some(Nm::from_mm(0.3));
        let mut has_override = false;

        apply_net_target_and_floor(
            Some(Nm::from_mm(0.2)),
            None,
            Nm::from_mm(0.25),
            Some(Nm::from_mm(0.15)),
            &mut net_target,
            &mut net_floor,
            &mut has_override,
        );

        assert!(has_override);
        assert_eq!(net_target, Some(Nm::from_mm(0.2)));
        assert_eq!(net_floor, Some(Nm::from_mm(0.2)));
    }

    #[test]
    fn apply_net_target_and_floor_boundary_equality_preserves_inheritance() {
        // When target_ov == board_floor and net_floor is None, net_floor stays None.
        let mut net_target = None;
        let mut net_floor = None;
        let mut has_override = false;
        apply_net_target_and_floor(
            Some(Nm::from_mm(0.2)),
            None,
            Nm::from_mm(0.25),
            Some(Nm::from_mm(0.2)),
            &mut net_target,
            &mut net_floor,
            &mut has_override,
        );
        assert!(has_override);
        assert_eq!(net_target, Some(Nm::from_mm(0.2)));
        assert_eq!(net_floor, None);

        // When floor_ov == board_target and net_target is None, net_target stays None.
        let mut net_target = None;
        let mut net_floor = None;
        let mut has_override = false;
        apply_net_target_and_floor(
            None,
            Some(Nm::from_mm(0.25)),
            Nm::from_mm(0.25),
            Some(Nm::from_mm(0.15)),
            &mut net_target,
            &mut net_floor,
            &mut has_override,
        );
        assert!(has_override);
        assert_eq!(net_target, None);
        assert_eq!(net_floor, Some(Nm::from_mm(0.25)));
    }

    #[test]
    fn fallback_via_drill_stays_strictly_below_small_diameters() {
        assert_eq!(fallback_via_drill(Nm::from_mm(0.6)), Nm::from_mm(0.3));
        assert_eq!(fallback_via_drill(Nm(10_000)), Nm(5_000));
        assert_eq!(fallback_via_drill(Nm(3)), Nm(1));
        assert_eq!(fallback_via_drill(Nm(2)), Nm(1));
        assert_eq!(fallback_via_drill(Nm(1)), Nm(0));
    }

    #[test]
    fn glob_match_handles_wildcards_backtracking_and_utf8() {
        assert!(glob_match("", ""));
        assert!(glob_match("*", ""));
        assert!(glob_match("***", "anything"));
        assert!(!glob_match("", "a"));
        assert!(!glob_match("?", ""));
        assert!(glob_match("?", "a"));
        assert!(glob_match("a*b", "ab"));
        assert!(glob_match("a*b", "axxxb"));
        assert!(!glob_match("a*b", "axxxbc"));
        assert!(glob_match("a*b*", "axxxbc"));
        assert!(glob_match("*GND*", "+3V3_GND_REF"));
        assert!(glob_match("CLK_?", "CLK_1"));
        assert!(!glob_match("CLK_?", "CLK_12"));
        assert!(glob_match("?é*Ω", "xé_net_Ω"));
        assert!(!glob_match("?é*Ω", "xé_net_A"));
    }

    #[test]
    fn setup_microvia_flags_and_minimums_and_clamping() {
        use crate::sexpr::parse_sexpr;
        use pcb_core::{Layer, LayerId, NetId, Point, Via, ViaKind};

        let layers = vec![
            Layer::new(LayerId(0), "F.Cu"),
            Layer::new(LayerId(1), "In1.Cu"),
            Layer::new(LayerId(2), "B.Cu"),
        ];
        let mut nets = vec![Net::new(NetId(1), "SIG")];
        let net_map = HashMap::from([("SIG".to_string(), NetId(1))]);

        let micro_via = Via {
            net: NetId(1),
            position: Point::mm(5.0, 5.0),
            diameter: Nm::from_mm(0.2),
            drill: Nm::from_mm(0.1),
            start_layer: LayerId(0),
            end_layer: LayerId(1),
            protection: None,
            kind: ViaKind::Micro,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        };

        let mut warnings = Vec::new();

        let default_ov = DesignRulesOverride::default();

        // (setup (uvias_allowed yes)) alone (no vias) sets allow_microvias = true and KicadPcbSetup.
        let root_yes_only = parse_sexpr("(kicad_pcb (setup (uvias_allowed yes)))").unwrap();
        let res_yes_only = resolve_design_rules(
            &RuleResolutionInput {
                root: &root_yes_only,
                kicad_pro_json: None,
                kicad_dru_src: None,
                overrides: &default_ov,
                layers: &layers,
                tracks: &[],
                vias: &[],
                net_name_map: &net_map,
            },
            &mut nets,
            &mut warnings,
        );
        assert!(res_yes_only.rules.allow_microvias);
        assert_eq!(res_yes_only.source, RuleSource::KicadPcbSetup);

        // (setup (uvias_allowed yes) (uvia_min_size 0.2) (uvia_min_drill 0.1))
        let root_yes = parse_sexpr(
            "(kicad_pcb (setup (uvias_allowed yes) (uvia_min_size 0.2) (uvia_min_drill 0.1)))",
        )
        .unwrap();
        let res_yes = resolve_design_rules(
            &RuleResolutionInput {
                root: &root_yes,
                kicad_pro_json: None,
                kicad_dru_src: None,
                overrides: &default_ov,
                layers: &layers,
                tracks: &[],
                vias: std::slice::from_ref(&micro_via),
                net_name_map: &net_map,
            },
            &mut nets,
            &mut warnings,
        );
        assert!(res_yes.rules.allow_microvias);
        assert_eq!(res_yes.rules.min_microvia_diameter, Some(Nm::from_mm(0.2)));
        assert_eq!(res_yes.rules.min_microvia_drill, Some(Nm::from_mm(0.1)));
        // Equal to effective min -> NOT inferred!
        assert_eq!(res_yes.source, RuleSource::KicadPcbSetup);

        // (setup (uvias_allowed no) (uvia_min_size 0) (uvia_min_drill 0)) prevents auto-enable and ignores 0.
        let root_no = parse_sexpr(
            "(kicad_pcb (setup (uvias_allowed no) (uvia_min_size 0) (uvia_min_drill 0)))",
        )
        .unwrap();
        let res_no = resolve_design_rules(
            &RuleResolutionInput {
                root: &root_no,
                kicad_pro_json: None,
                kicad_dru_src: None,
                overrides: &default_ov,
                layers: &layers,
                tracks: &[],
                vias: &[],
                net_name_map: &net_map,
            },
            &mut nets,
            &mut warnings,
        );
        assert!(!res_no.rules.allow_microvias);
        assert_eq!(res_no.rules.min_microvia_diameter, None);
        assert_eq!(res_no.rules.min_microvia_drill, None);

        // Non-positive setup values (-0.1) also ignored; explicit microvia drill >= diam is clamped.
        let root_neg = parse_sexpr(
            "(kicad_pcb (setup (uvias_allowed no) (uvia_min_size -0.1) (uvia_min_drill -0.1)))",
        )
        .unwrap();
        let res_neg = resolve_design_rules(
            &RuleResolutionInput {
                root: &root_neg,
                kicad_pro_json: None,
                kicad_dru_src: None,
                overrides: &default_ov,
                layers: &layers,
                tracks: &[],
                vias: std::slice::from_ref(&micro_via),
                net_name_map: &net_map,
            },
            &mut nets,
            &mut warnings,
        );
        assert!(!res_neg.rules.allow_microvias);

        // Clamp when effective_min_microvia_drill >= effective_min_microvia_diameter.
        let ov_clamp = DesignRulesOverride {
            min_microvia_diameter: Some(Nm::from_mm(0.2)),
            min_microvia_drill: Some(Nm::from_mm(0.2)),
            ..Default::default()
        };
        let empty_root = parse_sexpr("(kicad_pcb)").unwrap();
        let res_clamped = resolve_design_rules(
            &RuleResolutionInput {
                root: &empty_root,
                kicad_pro_json: None,
                kicad_dru_src: None,
                overrides: &ov_clamp,
                layers: &layers,
                tracks: &[],
                vias: &[],
                net_name_map: &net_map,
            },
            &mut nets,
            &mut warnings,
        );
        assert_eq!(res_clamped.rules.min_microvia_drill, Some(Nm::from_mm(0.1)));
    }

    #[test]
    fn copper_inference_separates_standard_and_microvias_and_respects_noise_floors() {
        use crate::sexpr::parse_sexpr;
        use pcb_core::{Layer, LayerId, NetId, Point, Via, ViaKind};

        let layers = vec![
            Layer::new(LayerId(0), "F.Cu"),
            Layer::new(LayerId(1), "In1.Cu"),
            Layer::new(LayerId(2), "B.Cu"),
        ];
        let mut nets = vec![Net::new(NetId(1), "SIG")];
        let net_map = HashMap::from([("SIG".to_string(), NetId(1))]);
        let empty_root = parse_sexpr("(kicad_pcb)").unwrap();
        let mut warnings = Vec::new();

        let std_via = Via {
            net: NetId(1),
            position: Point::mm(1.0, 1.0),
            diameter: Nm::from_mm(0.5),
            drill: Nm::from_mm(0.25),
            start_layer: LayerId(0),
            end_layer: LayerId(2),
            protection: None,
            kind: ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        };
        let tiny_std_via = Via {
            diameter: Nm::from_mm(0.5),
            drill: Nm(20_000), // exactly at noise floor -> must be ignored (> 20_000)
            ..std_via.clone()
        };
        let micro_via = Via {
            diameter: Nm::from_mm(0.18),
            drill: Nm::from_mm(0.08),
            start_layer: LayerId(0),
            end_layer: LayerId(1),
            kind: ViaKind::Micro,
            ..std_via.clone()
        };
        let tiny_micro_via = Via {
            diameter: Nm(20_000), // exactly at noise floor (> 20_000)
            drill: Nm(10_000),    // exactly at noise floor (> 10_000)
            ..micro_via.clone()
        };

        let default_ov = DesignRulesOverride::default();
        let vias_batch = [std_via, tiny_std_via, micro_via, tiny_micro_via];
        let res = resolve_design_rules(
            &RuleResolutionInput {
                root: &empty_root,
                kicad_pro_json: None,
                kicad_dru_src: None,
                overrides: &default_ov,
                layers: &layers,
                tracks: &[],
                vias: &vias_batch,
                net_name_map: &net_map,
            },
            &mut nets,
            &mut warnings,
        );
        assert_eq!(res.source, RuleSource::InferredFromCopper);
        assert_eq!(res.rules.via_diameter, Nm::from_mm(0.5));
        assert_eq!(res.rules.via_drill, Nm::from_mm(0.25));
        assert!(res.rules.allow_microvias);
        assert_eq!(res.rules.min_microvia_diameter, Some(Nm::from_mm(0.18)));
        assert_eq!(res.rules.min_microvia_drill, Some(Nm::from_mm(0.08)));

        // Standard via smaller than default microvia floor must NOT affect microvia inference.
        let small_std = Via {
            net: NetId(1),
            position: Point::mm(2.0, 2.0),
            diameter: Nm::from_mm(0.15),
            drill: Nm::from_mm(0.05),
            start_layer: LayerId(0),
            end_layer: LayerId(2),
            protection: None,
            kind: ViaKind::Standard,
            flashed_layers: None,
            remove_unused_layers: false,
            keep_end_layers: false,
        };
        let big_micro = Via {
            diameter: Nm::from_mm(0.3),
            drill: Nm::from_mm(0.15),
            start_layer: LayerId(0),
            end_layer: LayerId(1),
            kind: ViaKind::Micro,
            ..small_std.clone()
        };
        let vias_batch2 = [small_std, big_micro];
        let res2 = resolve_design_rules(
            &RuleResolutionInput {
                root: &empty_root,
                kicad_pro_json: None,
                kicad_dru_src: None,
                overrides: &default_ov,
                layers: &layers,
                tracks: &[],
                vias: &vias_batch2,
                net_name_map: &net_map,
            },
            &mut nets,
            &mut warnings,
        );
        assert_eq!(res2.rules.min_microvia_diameter, None);
        assert_eq!(res2.rules.min_microvia_drill, None);
    }

    #[test]
    fn clamp_net_via_targets_and_kicad_pro_microvia_zero_guards() {
        use pcb_core::NetId;

        let rules = DesignRules {
            via_diameter: Nm::from_mm(0.6),
            via_drill: Nm::from_mm(0.3),
            min_via_annular_ring: Some(Nm::from_mm(0.15)),
            ..DesignRules::default()
        };

        // Non-positive via_drill with positive via_diameter returns early without mutating.
        let mut net_bad = Net::new(NetId(1), "BAD");
        net_bad.via_diameter = Some(Nm::from_mm(0.4));
        net_bad.via_drill = Some(Nm::ZERO);
        clamp_net_via_targets(&mut net_bad, &rules);
        assert_eq!(net_bad.via_diameter, Some(Nm::from_mm(0.4)));
        assert_eq!(net_bad.via_drill, Some(Nm::ZERO));

        // eff_vd == min_diam_for_drill (0.3 + 2*0.15 = 0.6 == rules.via_diameter) leaves via_diameter None.
        let mut net_exact = Net::new(NetId(2), "EXACT");
        net_exact.via_drill = Some(Nm::from_mm(0.3));
        clamp_net_via_targets(&mut net_exact, &rules);
        assert_eq!(net_exact.via_diameter, None);

        // .kicad_pro with 0.0 / negative microvia rules must be ignored.
        let pro_zero: KicadPro = serde_json::from_str(
            r#"{"board":{"design_settings":{"rules":{"min_microvia_diameter":0.0,"min_microvia_drill":0.0}}}}"#,
        )
        .unwrap();
        let mut r = DesignRules::default();
        let mut dp_ctx = ProDiffPairContext::default();
        assert!(!apply_kicad_pro_rules(
            &pro_zero,
            &mut r,
            &mut [],
            &mut dp_ctx
        ));
        assert_eq!(r.min_microvia_diameter, None);
        assert_eq!(r.min_microvia_drill, None);

        let pro_neg: KicadPro = serde_json::from_str(
            r#"{"board":{"design_settings":{"rules":{"min_microvia_drill":-0.1}}}}"#,
        )
        .unwrap();
        assert!(!apply_kicad_pro_rules(
            &pro_neg,
            &mut r,
            &mut [],
            &mut dp_ctx
        ));
        assert_eq!(r.min_microvia_drill, None);
    }

    #[test]
    fn diff_pair_discovery_conflicts_overrides_and_pro_edge_cases() {
        use crate::kicad::{DiffPairOverride, LengthRuleOverride, SkewRuleOverride};
        use crate::sexpr::parse_sexpr;
        use pcb_core::{Layer, LayerId, LayerSet, NetId, RuleSeverity};

        // parse_pro_severity covers ignore & exclusion
        assert_eq!(parse_pro_severity(Some("ignore")), RuleSeverity::Ignore);
        assert_eq!(parse_pro_severity(Some("exclusion")), RuleSeverity::Ignore);
        assert_eq!(parse_pro_severity(Some("warning")), RuleSeverity::Warning);
        assert_eq!(parse_pro_severity(None), RuleSeverity::Error);

        // apply_meander_profile ignores 0 / negative / NaN values
        let mut prof = MeanderProfile::DEFAULT_SINGLE;
        apply_meander_profile(
            &KicadProMeanderProfile {
                min_amplitude: Some(0.0),
                max_amplitude: Some(0.0),
                spacing: Some(f64::NAN),
                corner_style: None,
                corner_radius_percentage: None,
                single_sided: None,
            },
            &mut prof,
        );
        assert_eq!(prof, MeanderProfile::DEFAULT_SINGLE);
        apply_meander_profile(
            &KicadProMeanderProfile {
                min_amplitude: Some(-1.0),
                max_amplitude: Some(f64::INFINITY),
                spacing: Some(0.0),
                corner_style: None,
                corner_radius_percentage: None,
                single_sided: None,
            },
            &mut prof,
        );
        assert_eq!(prof, MeanderProfile::DEFAULT_SINGLE);

        // Board with multiple pairs, conflicting netclasses, ignore_diff_pairs by pos/neg/base/trimmed,
        // override replacing auto pair, zero target overrides, gap_max-only, skew group <2 & dedup,
        // layer wildcard "*" and "*.Cu", and coupled_gap == standard -> intra_pair_clearance == None.
        let layers = vec![
            Layer::new(LayerId(0), "F.Cu"),
            Layer::new(LayerId(1), "B.Cu"),
        ];
        let mut nets = vec![
            Net::new(NetId(1), "W_P"),
            Net::new(NetId(2), "W_N"),
            Net::new(NetId(3), "G_P"),
            Net::new(NetId(4), "G_N"),
            Net::new(NetId(5), "V_P"),
            Net::new(NetId(6), "V_N"),
            Net::new(NetId(7), "OK_P"),
            Net::new(NetId(8), "OK_N"),
            Net::new(NetId(9), "B_P"),
            Net::new(NetId(10), "B_N"),
            Net::new(NetId(11), "C_P"),
            Net::new(NetId(12), "C_N"),
            Net::new(NetId(13), "D_P"),
            Net::new(NetId(14), "D_N"),
            Net::new(NetId(15), "FREE1"),
            Net::new(NetId(16), "FREE2"),
            Net::new(NetId(17), "T_P"),
            Net::new(NetId(18), "T_N"),
            Net::new(NetId(19), "PIGN_P"),
            Net::new(NetId(20), "PIGN_N"),
            Net::new(NetId(21), "ONE_P"),
            Net::new(NetId(22), "ONE_N"),
        ];
        let net_map: HashMap<String, NetId> = nets.iter().map(|n| (n.name.clone(), n.id)).collect();
        let pro_json = r#"{
          "board": {
            "design_settings": {
              "rules": {
                "min_clearance": 0.10
              }
            }
          },
          "net_settings": {
            "classes": [
              { "name": "Default", "track_width": 0.20, "clearance": 0.20, "diff_pair_width": 0.0, "diff_pair_gap": 0.0, "diff_pair_via_gap": 0.0 },
              { "name": "CW1", "priority": 1, "diff_pair_width": 0.18 },
              { "name": "CW2", "priority": 1, "diff_pair_width": 0.22 },
              { "name": "CG1", "priority": 1, "diff_pair_gap": 0.15 },
              { "name": "CG2", "priority": 1, "diff_pair_gap": 0.25 },
              { "name": "CV1", "priority": 1, "diff_pair_via_gap": 0.30 },
              { "name": "CV2", "priority": 1, "diff_pair_via_gap": 0.40 },
              { "name": "WIDE_CLR", "priority": 1, "clearance": 0.30 }
            ],
            "netclass_assignments": {
              "W_P": "CW1",
              "W_N": "CW2",
              "G_P": "CG1",
              "G_N": "CG2",
              "V_P": "CV1",
              "V_N": "CV2",
              "OK_P": "CW1",
              "OK_N": "CW1",
              "ONE_P": "CW1",
              "FREE1": "WIDE_CLR"
            }
          }
        }"#;
        let ov = DesignRulesOverride {
            ignore_diff_pairs: vec!["B_".into(), "T".into(), "PIGN_P".into(), "C_N".into()],
            diff_pairs: vec![
                DiffPairOverride {
                    name: "D_REPL".into(),
                    pos: "D_P".into(),
                    neg: "FREE1".into(), // overlaps only pos of auto D_P/D_N; FREE1 has clearance 0.30mm
                    trace_width: Some(Nm::from_um(250)),
                    coupled_gap: Some(Nm::from_um(220)), // > board 0.20mm, < FREE1 0.30mm
                    via_gap: Some(Nm::from_um(350)),
                    gap_min: None,
                    gap_max: Some(Nm::from_um(300)),
                    max_uncoupled: None,
                    severity: None,
                },
                DiffPairOverride {
                    name: "E_ZERO".into(),
                    pos: "D_N".into(),
                    neg: "FREE2".into(),
                    trace_width: Some(Nm::ZERO),
                    coupled_gap: Some(Nm::ZERO),
                    via_gap: Some(Nm::ZERO),
                    gap_min: None,
                    gap_max: None,
                    max_uncoupled: None,
                    severity: None,
                },
            ],
            length_rules: vec![LengthRuleOverride {
                name: "L_BOT".into(),
                nets: vec!["W_P".into()],
                layers: Some(vec!["B.Cu".into()]),
                min: Some(Nm::from_mm(1.0)),
                opt: None,
                max: None,
                severity: None,
            }],
            skew_rules: vec![
                SkewRuleOverride {
                    name: "SK_TRIM".into(),
                    diff_pair: Some("W".into()), // matches "W_" via strip_suffix('_')
                    nets: Vec::new(),
                    layers: Some(vec!["*".into()]),
                    min: None,
                    opt: None,
                    max: Some(Nm::from_um(100)),
                    severity: None,
                },
                SkewRuleOverride {
                    name: "SK_EXACT".into(),
                    diff_pair: Some("D_REPL".into()), // exact name match
                    nets: Vec::new(),
                    layers: Some(vec!["*.Cu".into()]),
                    min: None,
                    opt: None,
                    max: Some(Nm::from_um(100)),
                    severity: None,
                },
                SkewRuleOverride {
                    name: "SK_TOO_SMALL".into(),
                    diff_pair: None,
                    nets: vec!["W_P".into(), "W_P".into()], // dedups to 1 net -> skipped with warning
                    layers: None,
                    min: None,
                    opt: None,
                    max: Some(Nm::from_um(100)),
                    severity: None,
                },
                SkewRuleOverride {
                    name: "SK_GRP".into(),
                    diff_pair: None,
                    nets: vec!["W_P".into(), "B_P".into(), "W_P".into()], // dedups to 2 nets
                    layers: Some(vec!["F.Cu".into(), "B.Cu".into()]),
                    min: None,
                    opt: None,
                    max: Some(Nm::from_um(200)),
                    severity: None,
                },
            ],
            ..Default::default()
        };
        let empty_root = parse_sexpr("(kicad_pcb)").unwrap();
        let mut warnings = Vec::new();
        let res = resolve_design_rules(
            &RuleResolutionInput {
                root: &empty_root,
                kicad_pro_json: Some(pro_json),
                kicad_dru_src: None,
                overrides: &ov,
                layers: &layers,
                tracks: &[],
                vias: &[],
                net_name_map: &net_map,
            },
            &mut nets,
            &mut warnings,
        );

        // W, G, V, OK, ONE, D_REPL, E_ZERO remain (B, T, PIGN, C ignored; auto D replaced by D_REPL).
        assert_eq!(res.diff_pairs.len(), 7);
        assert_eq!(res.diff_pairs[0].id, DiffPairId(1));
        assert_eq!(res.diff_pairs[1].id, DiffPairId(2));
        let w_dp = res.diff_pairs.iter().find(|d| d.name == "W_").unwrap();
        let d_repl = res.diff_pairs.iter().find(|d| d.name == "D_REPL").unwrap();
        assert_eq!(d_repl.trace_width, Nm::from_um(250));
        assert_eq!(d_repl.coupled_gap, Nm::from_um(220));
        assert_eq!(d_repl.via_gap, Nm::from_um(350));
        // FREE1 has clearance 0.30 mm > 0.22 mm (while board clearance is 0.20 mm) => Some(220um).
        assert_eq!(d_repl.intra_pair_clearance, Some(Nm::from_um(220)));
        assert_eq!(d_repl.gap_rules.len(), 1);
        assert_eq!(d_repl.gap_rules[0].max, Some(Nm::from_um(300)));

        let e_zero = res.diff_pairs.iter().find(|d| d.name == "E_ZERO").unwrap();
        assert_eq!(e_zero.trace_width, Nm::from_um(200));
        assert_eq!(e_zero.coupled_gap, Nm::from_um(200));
        assert_eq!(e_zero.via_gap, Nm::from_um(200));
        // coupled_gap == standard clearance => intra_pair_clearance == None.
        assert_eq!(e_zero.intra_pair_clearance, None);

        // Exactly 3 conflict warnings (W, G, V; NOT OK or ONE!).
        assert_eq!(
            warnings
                .iter()
                .filter(|w| w.contains("conflicting netclass"))
                .count(),
            3
        );
        assert!(
            warnings
                .iter()
                .any(|w| w.contains("fewer than 2 valid nets"))
        );

        assert_eq!(res.length_rules[0].layers, LayerSet::Single(LayerId(1)));
        assert_eq!(res.skew_rules.len(), 3);
        assert_eq!(res.skew_rules[0].name, "SK_TRIM");
        assert_eq!(res.skew_rules[0].scope, SkewScope::IntraPair(w_dp.id));
        assert_eq!(res.skew_rules[1].name, "SK_EXACT");
        assert_eq!(res.skew_rules[1].scope, SkewScope::IntraPair(d_repl.id));
        assert_eq!(res.skew_rules[2].name, "SK_GRP");
        assert_eq!(res.skew_rules[2].layers, LayerSet::All);
    }
}
