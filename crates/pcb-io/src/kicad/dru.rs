//! KiCad `MatchDpSuffix` net-pairing algorithm and targeted `.kicad_dru` `(version 1)` parser.

use std::collections::{BTreeMap, HashMap};

use pcb_core::{
    DiffPair, DiffPairGapRule, DiffPairUncoupledRule, Layer, LayerId, LayerSet, LengthRule, Net,
    NetId, Nm, RuleSeverity, SkewRule, SkewScope,
};

use crate::sexpr::{SExpr, parse_sexpr, skip_sexpr, skip_ws_and_comments};

use super::layer_list_to_set;
use super::rules::{RuleSeverities, glob_match};

/// Exact port of KiCad's `DRC_ENGINE::MatchDpSuffix` / `BOARD::MatchDpSuffix` (KiCad 6.0–10.0).
///
/// Scans `net_name` right-to-left skipping trailing ASCII digits (`0`–`9`) and `'_'`, then
/// matches case-sensitive `'+'`/`'-'` or `'P'`/`'N'`.
///
/// Returns `Some((polarity, base_dp_name, complement_net_name))` where `polarity` is `+1` for
/// `'+'`/`'P'` and `-1` for `'-'`/`'N'`, or `None` when the net does not match.
pub(crate) fn match_dp_suffix(net_name: &str) -> Option<(i8, String, String)> {
    let mut matched: Option<(usize, usize, i8, char)> = None;
    for (byte_idx, ch) in net_name.char_indices().rev() {
        if ch.is_ascii_digit() || ch == '_' {
            continue;
        }
        let (pol, comp) = match ch {
            '+' => (1i8, '-'),
            '-' => (-1i8, '+'),
            'P' => (1i8, 'N'),
            'N' => (-1i8, 'P'),
            _ => break,
        };
        matched = Some((byte_idx, byte_idx + ch.len_utf8(), pol, comp));
        break;
    }

    let (start, end, polarity, comp_char) = matched?;
    let base = &net_name[..start];
    let tail = &net_name[end..];
    let mut complement = String::with_capacity(net_name.len());
    complement.push_str(base);
    complement.push(comp_char);
    complement.push_str(tail);
    Some((polarity, base.to_string(), complement))
}

#[derive(Clone, Debug)]
enum DruConstraint {
    DiffPairGap {
        min: Option<Nm>,
        opt: Option<Nm>,
        max: Option<Nm>,
    },
    DiffPairUncoupled {
        max: Nm,
    },
    Length {
        min: Option<Nm>,
        opt: Option<Nm>,
        max: Option<Nm>,
    },
    Skew {
        min: Option<Nm>,
        opt: Option<Nm>,
        max: Option<Nm>,
        within_diff_pairs: bool,
    },
}

#[derive(Clone, Debug)]
enum CondExpr {
    Or(Box<CondExpr>, Box<CondExpr>),
    And(Box<CondExpr>, Box<CondExpr>),
    Not(Box<CondExpr>),
    InDiffPair(String),
    IsCoupledDiffPair,
    NetClassEq { name: String, negated: bool },
    HasNetclass(String),
    NetNameEq { name: String, negated: bool },
}

#[derive(Clone, Debug)]
struct ParsedDruRule {
    name: String,
    layers: LayerSet,
    severity: Option<RuleSeverity>,
    condition: Option<CondExpr>,
    constraints: Vec<DruConstraint>,
}

/// Evaluation context for `.kicad_dru` condition expressions.
pub(super) struct DruEvalContext<'a> {
    pub(super) layers: &'a [Layer],
    pub(super) nets: &'a [Net],
    /// Constituent netclass names per `NetId` (at least `["Default"]` if unassigned).
    pub(super) net_classes: &'a HashMap<NetId, Vec<String>>,
    /// Effective composite netclass name string per `NetId` (e.g. `"Default"` or `"USB,HS"`).
    pub(super) effective_class_name: &'a HashMap<NetId, String>,
    pub(super) severities: RuleSeverities,
}

/// Parse a `.kicad_dru` `(version 1)` file and apply supported differential-pair, length, and
/// skew rules with KiCad's whole-constraint last-rule-wins semantics.
///
/// Unsupported rules, clauses, time-domain units (`ps`/`ns`), `A.fromTo`, unknown predicates, or
/// unsupported file versions emit per-rule non-fatal `ParseWarning`s without failing board load.
pub(super) fn apply_kicad_dru_rules(
    dru_src: &str,
    ctx: &DruEvalContext<'_>,
    diff_pairs: &mut [DiffPair],
    length_rules: &mut Vec<LengthRule>,
    skew_rules: &mut Vec<SkewRule>,
    warnings: &mut Vec<String>,
) -> bool {
    let parsed_rules = parse_dru_rules(dru_src, ctx.layers, warnings);
    if parsed_rules.is_empty() {
        return false;
    }

    // Build fast net -> diff-pair lookup for condition evaluation.
    let mut net_to_dp: HashMap<NetId, usize> = HashMap::with_capacity(diff_pairs.len() * 2);
    for (idx, dp) in diff_pairs.iter().enumerate() {
        net_to_dp.insert(dp.pos, idx);
        net_to_dp.insert(dp.neg, idx);
    }

    let all_layer_ids: Vec<LayerId> = ctx.layers.iter().map(|l| l.id).collect();
    let total_layers = all_layer_ids.len();

    // Whole-constraint last-rule-wins tables keyed by (target, layer).
    #[derive(Clone, Debug, PartialEq, Eq)]
    struct WinningBounds {
        rule_idx: usize,
        name: String,
        min: Option<Nm>,
        opt: Option<Nm>,
        max: Option<Nm>,
        severity: RuleSeverity,
    }
    #[derive(Clone, Debug, PartialEq, Eq)]
    struct WinningUncoupled {
        name: String,
        max: Nm,
        severity: RuleSeverity,
    }

    let mut gap_winners: BTreeMap<(usize, LayerId), WinningBounds> = BTreeMap::new();
    let mut unc_winners: BTreeMap<(usize, LayerId), WinningUncoupled> = BTreeMap::new();
    let mut len_winners: BTreeMap<(NetId, LayerId), WinningBounds> = BTreeMap::new();
    let mut intra_skew_winners: BTreeMap<(usize, LayerId), WinningBounds> = BTreeMap::new();
    let mut group_skew_winners: BTreeMap<(Vec<NetId>, LayerId), WinningBounds> = BTreeMap::new();

    let mut applied = false;

    for (rule_idx, rule) in parsed_rules.iter().enumerate() {
        let matched_layers: Vec<LayerId> = all_layer_ids
            .iter()
            .copied()
            .filter(|&l| rule.layers.contains(l))
            .collect();
        if matched_layers.is_empty() {
            continue;
        }

        // Evaluate condition across all nets on the board.
        let matched_nets: Vec<NetId> = ctx
            .nets
            .iter()
            .filter(|net| {
                eval_cond_for_net(rule.condition.as_ref(), net, ctx, diff_pairs, &net_to_dp)
            })
            .map(|n| n.id)
            .collect();

        // Diff pairs matched by this rule (either leg matches the condition).
        let mut matched_dps: Vec<usize> = Vec::new();
        for (dp_idx, dp) in diff_pairs.iter().enumerate() {
            if matched_nets.contains(&dp.pos) || matched_nets.contains(&dp.neg) {
                matched_dps.push(dp_idx);
            }
        }

        for constraint in &rule.constraints {
            match constraint {
                DruConstraint::DiffPairGap { min, opt, max } => {
                    let sev = rule
                        .severity
                        .unwrap_or(ctx.severities.diff_pair_gap_out_of_range);
                    for &dp_idx in &matched_dps {
                        for &lid in &matched_layers {
                            gap_winners.insert(
                                (dp_idx, lid),
                                WinningBounds {
                                    rule_idx,
                                    name: rule.name.clone(),
                                    min: *min,
                                    opt: *opt,
                                    max: *max,
                                    severity: sev,
                                },
                            );
                            applied = true;
                        }
                    }
                }
                DruConstraint::DiffPairUncoupled { max } => {
                    let sev = rule
                        .severity
                        .unwrap_or(ctx.severities.diff_pair_uncoupled_length_too_long);
                    for &dp_idx in &matched_dps {
                        for &lid in &matched_layers {
                            unc_winners.insert(
                                (dp_idx, lid),
                                WinningUncoupled {
                                    name: rule.name.clone(),
                                    max: *max,
                                    severity: sev,
                                },
                            );
                            applied = true;
                        }
                    }
                }
                DruConstraint::Length { min, opt, max } => {
                    let sev = rule.severity.unwrap_or(ctx.severities.length_out_of_range);
                    for &nid in &matched_nets {
                        for &lid in &matched_layers {
                            len_winners.insert(
                                (nid, lid),
                                WinningBounds {
                                    rule_idx,
                                    name: rule.name.clone(),
                                    min: *min,
                                    opt: *opt,
                                    max: *max,
                                    severity: sev,
                                },
                            );
                            applied = true;
                        }
                    }
                }
                DruConstraint::Skew {
                    min,
                    opt,
                    max,
                    within_diff_pairs,
                } => {
                    let sev = rule.severity.unwrap_or(ctx.severities.skew_out_of_range);
                    if *within_diff_pairs {
                        for &dp_idx in &matched_dps {
                            for &lid in &matched_layers {
                                intra_skew_winners.insert(
                                    (dp_idx, lid),
                                    WinningBounds {
                                        rule_idx,
                                        name: rule.name.clone(),
                                        min: *min,
                                        opt: *opt,
                                        max: *max,
                                        severity: sev,
                                    },
                                );
                                applied = true;
                            }
                        }
                    } else if matched_nets.len() >= 2 {
                        let mut group = matched_nets.clone();
                        group.sort_unstable();
                        group.dedup();
                        if group.len() >= 2 {
                            for &lid in &matched_layers {
                                group_skew_winners.insert(
                                    (group.clone(), lid),
                                    WinningBounds {
                                        rule_idx,
                                        name: rule.name.clone(),
                                        min: *min,
                                        opt: *opt,
                                        max: *max,
                                        severity: sev,
                                    },
                                );
                                applied = true;
                            }
                        }
                    }
                }
            }
        }
    }

    // Materialize winning diff_pair_gap & diff_pair_uncoupled rules per DiffPair.
    for (dp_idx, dp) in diff_pairs.iter_mut().enumerate() {
        let gap_by_val = coalesce_for_target(&gap_winners, dp_idx, &all_layer_ids);
        // Pick the latest winning non-Ignore rule (by `.kicad_dru` rule_idx) that specifies a
        // positive `opt` target; otherwise retain `.kicad_pro` netclass target as fallback.
        if let Some(opt_gap) = gap_by_val
            .iter()
            .filter(|(w, _)| w.severity != RuleSeverity::Ignore)
            .filter_map(|(w, _)| w.opt.filter(|&o| o > Nm::ZERO).map(|o| (w.rule_idx, o)))
            .max_by_key(|&(idx, _)| idx)
            .map(|(_, o)| o)
        {
            dp.coupled_gap = opt_gap;
        }
        for (w, ls) in gap_by_val {
            dp.gap_rules.push(DiffPairGapRule {
                name: w.name,
                layers: layer_list_to_set(ls, total_layers),
                min: w.min,
                opt: w.opt,
                max: w.max,
                severity: w.severity,
            });
        }

        for (w, ls) in coalesce_for_target(&unc_winners, dp_idx, &all_layer_ids) {
            dp.uncoupled_rules.push(DiffPairUncoupledRule {
                name: w.name,
                layers: layer_list_to_set(ls, total_layers),
                max: w.max,
                severity: w.severity,
            });
        }
    }

    // Materialize winning length rules: coalesce layers per (net, winning_rule), then group nets
    // sharing identical (winning_rule, layers) into one LengthRule.
    let mut grouped_len: Vec<(WinningBounds, LayerSet, Vec<NetId>)> = Vec::new();
    for (nid, entries) in coalesce_map(len_winners) {
        for (w, ls) in entries {
            let lset = layer_list_to_set(ls, total_layers);
            if let Some((_, _, nets)) = grouped_len
                .iter_mut()
                .find(|(kw, kl, _)| kw == &w && kl == &lset)
            {
                nets.push(nid);
            } else {
                grouped_len.push((w, lset, vec![nid]));
            }
        }
    }
    grouped_len.sort_by_key(|(w, _, _)| w.rule_idx);
    for (w, layers, nets) in grouped_len {
        length_rules.push(LengthRule {
            name: w.name,
            nets,
            layers,
            min: w.min,
            opt: w.opt,
            max: w.max,
            severity: w.severity,
        });
    }

    // Materialize winning intra-pair skew rules.
    for (dp_idx, dp) in diff_pairs.iter().enumerate() {
        for (w, ls) in coalesce_for_target(&intra_skew_winners, dp_idx, &all_layer_ids) {
            skew_rules.push(SkewRule {
                name: w.name,
                scope: SkewScope::IntraPair(dp.id),
                layers: layer_list_to_set(ls, total_layers),
                min: w.min,
                opt: w.opt,
                max: w.max,
                severity: w.severity,
            });
        }
    }

    // Materialize winning net-group skew rules.
    for (group, entries) in coalesce_map(group_skew_winners) {
        for (w, ls) in entries {
            skew_rules.push(SkewRule {
                name: w.name,
                scope: SkewScope::Group(group.clone()),
                layers: layer_list_to_set(ls, total_layers),
                min: w.min,
                opt: w.opt,
                max: w.max,
                severity: w.severity,
            });
        }
    }

    applied
}

fn coalesce_for_target<V: Clone + Eq>(
    winners: &BTreeMap<(usize, LayerId), V>,
    target: usize,
    all_layers: &[LayerId],
) -> Vec<(V, Vec<LayerId>)> {
    let mut out: Vec<(V, Vec<LayerId>)> = Vec::new();
    for &lid in all_layers {
        if let Some(w) = winners.get(&(target, lid)) {
            if let Some((_, ls)) = out.iter_mut().find(|(k, _)| k == w) {
                ls.push(lid);
            } else {
                out.push((w.clone(), vec![lid]));
            }
        }
    }
    out
}

fn coalesce_map<K: Ord, V: Eq>(
    winners: BTreeMap<(K, LayerId), V>,
) -> BTreeMap<K, Vec<(V, Vec<LayerId>)>> {
    let mut out: BTreeMap<K, Vec<(V, Vec<LayerId>)>> = BTreeMap::new();
    for ((key, lid), w) in winners {
        let entries = out.entry(key).or_default();
        if let Some((_, ls)) = entries.iter_mut().find(|(k, _)| k == &w) {
            ls.push(lid);
        } else {
            entries.push((w, vec![lid]));
        }
    }
    out
}

fn eval_cond_for_net(
    cond: Option<&CondExpr>,
    net: &Net,
    ctx: &DruEvalContext<'_>,
    diff_pairs: &[DiffPair],
    net_to_dp: &HashMap<NetId, usize>,
) -> bool {
    let Some(expr) = cond else {
        return true;
    };
    eval_cond_expr(expr, net, ctx, diff_pairs, net_to_dp)
}

fn eval_cond_expr(
    expr: &CondExpr,
    net: &Net,
    ctx: &DruEvalContext<'_>,
    diff_pairs: &[DiffPair],
    net_to_dp: &HashMap<NetId, usize>,
) -> bool {
    match expr {
        CondExpr::Or(a, b) => {
            eval_cond_expr(a, net, ctx, diff_pairs, net_to_dp)
                || eval_cond_expr(b, net, ctx, diff_pairs, net_to_dp)
        }
        CondExpr::And(a, b) => {
            eval_cond_expr(a, net, ctx, diff_pairs, net_to_dp)
                && eval_cond_expr(b, net, ctx, diff_pairs, net_to_dp)
        }
        CondExpr::Not(inner) => !eval_cond_expr(inner, net, ctx, diff_pairs, net_to_dp),
        CondExpr::InDiffPair(pattern) => {
            let Some(&dp_idx) = net_to_dp.get(&net.id) else {
                return false;
            };
            let base = &diff_pairs[dp_idx].name;
            if glob_match(pattern, base) {
                return true;
            }
            if let Some(trimmed) = base.strip_suffix('_')
                && glob_match(pattern, trimmed)
            {
                return true;
            }
            false
        }
        CondExpr::IsCoupledDiffPair => net_to_dp.contains_key(&net.id),
        CondExpr::NetClassEq { name, negated } => {
            let eff = ctx
                .effective_class_name
                .get(&net.id)
                .map_or("Default", String::as_str);
            let eq = eff == name;
            if *negated { !eq } else { eq }
        }
        CondExpr::HasNetclass(pattern) => {
            if let Some(classes) = ctx.net_classes.get(&net.id) {
                classes.iter().any(|c| glob_match(pattern, c))
            } else {
                glob_match(pattern, "Default")
            }
        }
        CondExpr::NetNameEq { name, negated } => {
            let eq = net.name == *name;
            if *negated { !eq } else { eq }
        }
    }
}

fn parse_dru_rules(
    dru_src: &str,
    layers: &[Layer],
    warnings: &mut Vec<String>,
) -> Vec<ParsedDruRule> {
    let mut exprs: Vec<SExpr<'_>> = Vec::new();
    let mut rest = dru_src;
    loop {
        let next = skip_ws_and_comments(rest);
        if next.is_empty() {
            break;
        }
        let slice = match skip_sexpr(&mut rest) {
            Ok(s) => s,
            Err(err) => {
                warnings.push(format!(".kicad_dru syntax error: {err}"));
                return Vec::new();
            }
        };
        match parse_sexpr(slice) {
            Ok(node) => exprs.push(node),
            Err(err) => {
                warnings.push(format!(".kicad_dru parse error: {err}"));
                return Vec::new();
            }
        }
    }

    if exprs.is_empty() {
        return Vec::new();
    }

    // First top-level clause must be `(version 1)`.
    let version_ok = exprs.first().is_some_and(|e| {
        e.tag() == Some("version")
            && e.as_list().and_then(|l| l.get(1)).and_then(SExpr::as_u32) == Some(1)
    });
    if !version_ok {
        let found = exprs
            .first()
            .and_then(|e| {
                if e.tag() == Some("version") {
                    e.as_list().and_then(|l| l.get(1)).and_then(SExpr::as_atom)
                } else {
                    e.tag()
                }
            })
            .unwrap_or("<missing>");
        warnings.push(format!(
            "unsupported .kicad_dru version '{found}' (only '(version 1)' is supported); custom rules were not applied"
        ));
        return Vec::new();
    }

    let mut rules = Vec::new();
    for expr in exprs.iter().skip(1) {
        let Some(items) = expr.as_list() else {
            continue;
        };
        let tag = items.first().and_then(SExpr::as_atom).unwrap_or("");
        if tag != "rule" {
            warnings.push(format!(
                ".kicad_dru: ignoring unsupported top-level clause '({tag} ...)'"
            ));
            continue;
        }
        let rule_name = items
            .get(1)
            .and_then(SExpr::as_atom)
            .unwrap_or("<unnamed>")
            .to_string();

        let mut layer_set = LayerSet::All;
        let mut severity: Option<RuleSeverity> = None;
        let mut condition: Option<CondExpr> = None;
        let mut constraints: Vec<DruConstraint> = Vec::new();
        let mut skip_rule = false;

        for clause in items.iter().skip(2) {
            let Some(c_items) = clause.as_list() else {
                continue;
            };
            let c_tag = c_items.first().and_then(SExpr::as_atom).unwrap_or("");
            match c_tag {
                "layer" => {
                    let Some(spec) = c_items.get(1).and_then(SExpr::as_atom) else {
                        warnings.push(format!(
                            ".kicad_dru rule '{rule_name}': malformed (layer ...) clause; skipping rule"
                        ));
                        skip_rule = true;
                        break;
                    };
                    match resolve_dru_layer_spec(spec, layers) {
                        Some(ls) => layer_set = ls,
                        None => {
                            warnings.push(format!(
                                ".kicad_dru rule '{rule_name}': layer '{spec}' matched no copper layers; skipping rule"
                            ));
                            skip_rule = true;
                            break;
                        }
                    }
                }
                "severity" => {
                    let sev_str = c_items.get(1).and_then(SExpr::as_atom).unwrap_or("");
                    match sev_str {
                        "error" => severity = Some(RuleSeverity::Error),
                        "warning" => severity = Some(RuleSeverity::Warning),
                        "ignore" => severity = Some(RuleSeverity::Ignore),
                        "exclusion" => {
                            warnings.push(format!(
                                ".kicad_dru rule '{rule_name}': severity 'exclusion' mapped to Ignore"
                            ));
                            severity = Some(RuleSeverity::Ignore);
                        }
                        other => {
                            warnings.push(format!(
                                ".kicad_dru rule '{rule_name}': unrecognized severity '{other}'; defaulting to board severity"
                            ));
                        }
                    }
                }
                "condition" => {
                    let Some(cond_str) = c_items.get(1).and_then(SExpr::as_atom) else {
                        warnings.push(format!(
                            ".kicad_dru rule '{rule_name}': malformed (condition ...) clause; skipping rule"
                        ));
                        skip_rule = true;
                        break;
                    };
                    match parse_condition_expr(cond_str) {
                        Ok(parsed) => condition = Some(parsed),
                        Err(reason) => {
                            warnings.push(format!(
                                ".kicad_dru rule '{rule_name}': unsupported condition ({reason}); skipping rule"
                            ));
                            skip_rule = true;
                            break;
                        }
                    }
                }
                "constraint" => {
                    if let Some(c) = parse_dru_constraint(&rule_name, c_items, warnings) {
                        constraints.push(c);
                    }
                }
                other => {
                    warnings.push(format!(
                        ".kicad_dru rule '{rule_name}': ignoring unsupported clause '({other} ...)'"
                    ));
                }
            }
        }

        if !skip_rule && !constraints.is_empty() {
            rules.push(ParsedDruRule {
                name: rule_name,
                layers: layer_set,
                severity,
                condition,
                constraints,
            });
        }
    }

    rules
}

fn resolve_dru_layer_spec(spec: &str, layers: &[Layer]) -> Option<LayerSet> {
    if layers.is_empty() {
        return None;
    }
    let matched: Vec<LayerId> = match spec {
        "outer" => {
            let mut out = Vec::new();
            if let Some(first) = layers.first() {
                out.push(first.id);
            }
            if let Some(last) = layers.last()
                && !out.contains(&last.id)
            {
                out.push(last.id);
            }
            out
        }
        "inner" => {
            if layers.len() <= 2 {
                Vec::new()
            } else {
                layers[1..layers.len() - 1].iter().map(|l| l.id).collect()
            }
        }
        pattern => layers
            .iter()
            .filter(|l| glob_match(pattern, &l.name))
            .map(|l| l.id)
            .collect(),
    };
    if matched.is_empty() {
        None
    } else {
        Some(layer_list_to_set(matched, layers.len()))
    }
}

fn parse_dru_constraint(
    rule_name: &str,
    items: &[SExpr<'_>],
    warnings: &mut Vec<String>,
) -> Option<DruConstraint> {
    let kind = items.get(1).and_then(SExpr::as_atom)?;
    if !matches!(
        kind,
        "diff_pair_gap" | "diff_pair_uncoupled" | "length" | "skew"
    ) {
        warnings.push(format!(
            ".kicad_dru rule '{rule_name}': unsupported constraint '{kind}' was not applied"
        ));
        return None;
    }

    let mut min: Option<Nm> = None;
    let mut opt: Option<Nm> = None;
    let mut max: Option<Nm> = None;
    let mut within_diff_pairs = false;

    for arg in items.iter().skip(2) {
        let Some(arg_list) = arg.as_list() else {
            continue;
        };
        let arg_tag = arg_list.first().and_then(SExpr::as_atom).unwrap_or("");
        match arg_tag {
            "min" | "opt" | "max" => {
                let Some(val_str) = arg_list.get(1).and_then(SExpr::as_atom) else {
                    warnings.push(format!(
                        ".kicad_dru rule '{rule_name}': missing value for ({arg_tag} ...) in '{kind}'"
                    ));
                    return None;
                };
                match parse_dru_distance(val_str) {
                    Ok(nm) => match arg_tag {
                        "min" => min = Some(nm),
                        "opt" => opt = Some(nm),
                        "max" => max = Some(nm),
                        _ => unreachable!(),
                    },
                    Err(reason) => {
                        warnings.push(format!(
                            ".kicad_dru rule '{rule_name}': unsupported value '{val_str}' in '{kind}' ({reason}); skipping constraint"
                        ));
                        return None;
                    }
                }
            }
            "within_diff_pairs" if kind == "skew" => {
                within_diff_pairs = true;
            }
            other => {
                warnings.push(format!(
                    ".kicad_dru rule '{rule_name}': ignoring unsupported argument '({other} ...)' in '{kind}'"
                ));
            }
        }
    }

    // Validate non-negative and min <= opt <= max ordering.
    if min.is_some_and(|v| v < Nm::ZERO)
        || opt.is_some_and(|v| v < Nm::ZERO)
        || max.is_some_and(|v| v < Nm::ZERO)
        || min.zip(opt).is_some_and(|(a, b)| a > b)
        || opt.zip(max).is_some_and(|(a, b)| a > b)
        || min.zip(max).is_some_and(|(a, b)| a > b)
    {
        warnings.push(format!(
            ".kicad_dru rule '{rule_name}': invalid negative or misordered bounds in '{kind}'; skipping constraint"
        ));
        return None;
    }

    match kind {
        "diff_pair_gap" => {
            if min.is_none() && opt.is_none() && max.is_none() {
                return None;
            }
            Some(DruConstraint::DiffPairGap { min, opt, max })
        }
        "diff_pair_uncoupled" => {
            let Some(max_val) = max else {
                warnings.push(format!(
                    ".kicad_dru rule '{rule_name}': 'diff_pair_uncoupled' requires (max ...); skipping constraint"
                ));
                return None;
            };
            Some(DruConstraint::DiffPairUncoupled { max: max_val })
        }
        "length" => {
            if min.is_none() && opt.is_none() && max.is_none() {
                return None;
            }
            Some(DruConstraint::Length { min, opt, max })
        }
        "skew" => {
            if min.is_none() && opt.is_none() && max.is_none() {
                return None;
            }
            Some(DruConstraint::Skew {
                min,
                opt,
                max,
                within_diff_pairs,
            })
        }
        _ => unreachable!(),
    }
}

/// Parse a `.kicad_dru` distance literal (`mm`, `mil`, `in`, `um`), rejecting KiCad 10 time-domain
/// units (`ps`, `ns`) with a clear diagnostic reason.
fn parse_dru_distance(raw: &str) -> Result<Nm, &'static str> {
    let s = raw.trim();
    if let Some(num) = s.strip_suffix("ps")
        && num.trim().parse::<f64>().is_ok()
    {
        return Err("time-domain 'ps' units are not supported");
    }
    if let Some(num) = s.strip_suffix("ns")
        && num.trim().parse::<f64>().is_ok()
    {
        return Err("time-domain 'ns' units are not supported");
    }
    if let Some(num) = s.strip_suffix("mm") {
        let v: f64 = num.trim().parse().map_err(|_| "invalid mm number")?;
        return if v.is_finite() {
            Ok(Nm::from_mm(v))
        } else {
            Err("non-finite mm value")
        };
    }
    if let Some(num) = s.strip_suffix("mil") {
        let v: f64 = num.trim().parse().map_err(|_| "invalid mil number")?;
        return if v.is_finite() {
            Ok(Nm::from_mm(v * 0.0254))
        } else {
            Err("non-finite mil value")
        };
    }
    if let Some(num) = s.strip_suffix("in") {
        let v: f64 = num.trim().parse().map_err(|_| "invalid in number")?;
        return if v.is_finite() {
            Ok(Nm::from_mm(v * 25.4))
        } else {
            Err("non-finite in value")
        };
    }
    if let Some(num) = s.strip_suffix("um") {
        let v: f64 = num.trim().parse().map_err(|_| "invalid um number")?;
        return if v.is_finite() {
            Ok(Nm((v * 1_000.0).round() as i64))
        } else {
            Err("non-finite um value")
        };
    }
    if let Ok(v) = s.parse::<f64>()
        && v == 0.0
    {
        return Ok(Nm::ZERO);
    }
    Err("unrecognized distance unit")
}

// ---------------------------------------------------------------------------
// Recursive-descent parser for `.kicad_dru` `(condition "...")` expressions
// ---------------------------------------------------------------------------

#[derive(Clone, Debug, PartialEq, Eq)]
enum Tok {
    LParen,
    RParen,
    And,
    Or,
    Not,
    Eq,
    Ne,
    Dot,
    Comma,
    Ident(String),
    Str(String),
}

fn tokenize_cond(input: &str) -> Result<Vec<Tok>, String> {
    let mut toks = Vec::new();
    let mut s = input;
    while !s.is_empty() {
        s = s.trim_start();
        if s.is_empty() {
            break;
        }
        if let Some(rest) = s.strip_prefix("&&") {
            toks.push(Tok::And);
            s = rest;
        } else if let Some(rest) = s.strip_prefix("||") {
            toks.push(Tok::Or);
            s = rest;
        } else if let Some(rest) = s.strip_prefix("==") {
            toks.push(Tok::Eq);
            s = rest;
        } else if let Some(rest) = s.strip_prefix("!=") {
            toks.push(Tok::Ne);
            s = rest;
        } else if let Some(rest) = s.strip_prefix('(') {
            toks.push(Tok::LParen);
            s = rest;
        } else if let Some(rest) = s.strip_prefix(')') {
            toks.push(Tok::RParen);
            s = rest;
        } else if let Some(rest) = s.strip_prefix('.') {
            toks.push(Tok::Dot);
            s = rest;
        } else if let Some(rest) = s.strip_prefix(',') {
            toks.push(Tok::Comma);
            s = rest;
        } else if let Some(rest) = s.strip_prefix('!') {
            toks.push(Tok::Not);
            s = rest;
        } else if s.starts_with('\'') || s.starts_with('"') {
            let quote = s.as_bytes()[0] as char;
            let mut chars = s[1..].chars();
            let mut out = String::new();
            let mut closed = false;
            while let Some(ch) = chars.next() {
                if ch == '\\' {
                    if let Some(esc) = chars.next() {
                        out.push(esc);
                    }
                } else if ch == quote {
                    closed = true;
                    break;
                } else {
                    out.push(ch);
                }
            }
            if !closed {
                return Err("unterminated string literal".into());
            }
            toks.push(Tok::Str(out));
            s = chars.as_str();
        } else if s
            .as_bytes()
            .first()
            .is_some_and(|b| b.is_ascii_alphabetic() || *b == b'_')
        {
            let end = s
                .bytes()
                .take_while(|b| b.is_ascii_alphanumeric() || *b == b'_')
                .count();
            if end == 0 {
                return Err("expected identifier".into());
            }
            toks.push(Tok::Ident(s[..end].to_string()));
            s = &s[end..];
        } else {
            let bad = s.chars().next().unwrap();
            return Err(format!("unexpected character '{bad}'"));
        }
    }
    Ok(toks)
}

struct CondParser<'a> {
    toks: &'a [Tok],
    pos: usize,
}

impl<'a> CondParser<'a> {
    fn peek(&self) -> Option<&'a Tok> {
        self.toks.get(self.pos)
    }

    fn next(&mut self) -> Option<&'a Tok> {
        let t = self.toks.get(self.pos)?;
        self.pos += 1;
        Some(t)
    }

    fn parse_or(&mut self) -> Result<CondExpr, String> {
        let mut lhs = self.parse_and()?;
        while self.peek() == Some(&Tok::Or) {
            self.next();
            let rhs = self.parse_and()?;
            lhs = CondExpr::Or(Box::new(lhs), Box::new(rhs));
        }
        Ok(lhs)
    }

    fn parse_and(&mut self) -> Result<CondExpr, String> {
        let mut lhs = self.parse_unary()?;
        while self.peek() == Some(&Tok::And) {
            self.next();
            let rhs = self.parse_unary()?;
            lhs = CondExpr::And(Box::new(lhs), Box::new(rhs));
        }
        Ok(lhs)
    }

    fn parse_unary(&mut self) -> Result<CondExpr, String> {
        if self.peek() == Some(&Tok::Not) {
            self.next();
            let inner = self.parse_unary()?;
            return Ok(CondExpr::Not(Box::new(inner)));
        }
        self.parse_primary()
    }

    fn parse_primary(&mut self) -> Result<CondExpr, String> {
        if self.peek() == Some(&Tok::LParen) {
            self.next();
            let expr = self.parse_or()?;
            if self.next() != Some(&Tok::RParen) {
                return Err("expected ')'".into());
            }
            return Ok(expr);
        }

        let Some(Tok::Ident(obj)) = self.next() else {
            return Err("expected predicate identifier".into());
        };
        if self.next() != Some(&Tok::Dot) {
            return Err(format!("expected '.' after '{obj}'"));
        }
        let Some(Tok::Ident(member)) = self.next() else {
            return Err(format!("expected member name after '{obj}.'"));
        };

        // Function call form: `obj.member(...)`
        if self.peek() == Some(&Tok::LParen) {
            self.next();
            let mut args: Vec<String> = Vec::new();
            if self.peek() != Some(&Tok::RParen) {
                loop {
                    match self.next() {
                        Some(Tok::Str(s)) => args.push(s.clone()),
                        _ => return Err(format!("expected string argument in '{obj}.{member}'")),
                    }
                    if self.peek() == Some(&Tok::Comma) {
                        self.next();
                    } else {
                        break;
                    }
                }
            }
            if self.next() != Some(&Tok::RParen) {
                return Err(format!("expected ')' after '{obj}.{member}'"));
            }

            match (obj.as_str(), member.as_str()) {
                ("A", "inDiffPair") => {
                    if args.len() != 1 || args[0].is_empty() {
                        return Err("A.inDiffPair requires 1 non-empty pattern argument".into());
                    }
                    Ok(CondExpr::InDiffPair(args.remove(0)))
                }
                ("AB", "isCoupledDiffPair") => {
                    if !args.is_empty() {
                        return Err("AB.isCoupledDiffPair takes 0 arguments".into());
                    }
                    Ok(CondExpr::IsCoupledDiffPair)
                }
                ("A", "hasNetclass") => {
                    if args.len() != 1 || args[0].is_empty() {
                        return Err("A.hasNetclass requires 1 non-empty pattern argument".into());
                    }
                    Ok(CondExpr::HasNetclass(args.remove(0)))
                }
                _ => Err(format!("unknown predicate '{obj}.{member}(...)'")),
            }
        } else {
            // Property comparison form: `A.NetClass == '...'` or `A.NetName == '...'`
            let negated = match self.next() {
                Some(Tok::Eq) => false,
                Some(Tok::Ne) => true,
                _ => return Err(format!("expected '==' or '!=' after '{obj}.{member}'")),
            };
            let Some(Tok::Str(val)) = self.next() else {
                return Err(format!("expected string literal after '{obj}.{member}'"));
            };
            match (obj.as_str(), member.as_str()) {
                ("A", "NetClass") => Ok(CondExpr::NetClassEq {
                    name: val.clone(),
                    negated,
                }),
                ("A", "NetName") => Ok(CondExpr::NetNameEq {
                    name: val.clone(),
                    negated,
                }),
                _ => Err(format!("unknown property '{obj}.{member}'")),
            }
        }
    }
}

fn parse_condition_expr(input: &str) -> Result<CondExpr, String> {
    let toks = tokenize_cond(input)?;
    if toks.is_empty() {
        return Err("empty condition".into());
    }
    let mut parser = CondParser {
        toks: &toks,
        pos: 0,
    };
    let expr = parser.parse_or()?;
    if parser.pos != parser.toks.len() {
        return Err("unexpected trailing tokens in condition".into());
    }
    Ok(expr)
}

#[cfg(test)]
mod tests {
    use super::*;
    use pcb_core::DiffPairId;

    #[test]
    fn match_dp_suffix_handles_both_polarities_and_digits() {
        assert_eq!(
            match_dp_suffix("USB_P"),
            Some((1, "USB_".into(), "USB_N".into()))
        );
        assert_eq!(
            match_dp_suffix("USB_N"),
            Some((-1, "USB_".into(), "USB_P".into()))
        );
        assert_eq!(
            match_dp_suffix("SIG+"),
            Some((1, "SIG".into(), "SIG-".into()))
        );
        assert_eq!(
            match_dp_suffix("SIG-"),
            Some((-1, "SIG".into(), "SIG+".into()))
        );
        assert_eq!(
            match_dp_suffix("LVDS_N0"),
            Some((-1, "LVDS_".into(), "LVDS_P0".into()))
        );
        assert_eq!(match_dp_suffix("GND"), None);
    }

    #[test]
    fn dru_parser_conditions_layers_constraints_and_units_edge_cases() {
        // parse_dru_distance boundaries: bare 0 succeeds, bare 1 fails, negative fails on constraint.
        assert_eq!(parse_dru_distance("0"), Ok(Nm::ZERO));
        assert!(parse_dru_distance("1").is_err());
        assert_eq!(parse_dru_distance("10um"), Ok(Nm(10_000)));
        assert_eq!(parse_dru_distance("10mil"), Ok(Nm(254_000)));
        assert_eq!(parse_dru_distance("1in"), Ok(Nm(25_400_000)));
        assert!(parse_dru_distance("100ps").is_err());
        assert!(parse_dru_distance("1ns").is_err());

        // tokenize_cond & parse_condition_expr: !, !=, ==, &&, ||, (), escaped strings, errors.
        assert!(parse_condition_expr("!(A.NetName == 'X') && A.NetClass != 'DDR'").is_ok());
        assert!(parse_condition_expr("A.NetName != 'a\\'b' || A.NetClass == \"DDR\"").is_ok());
        assert!(parse_condition_expr("A.inDiffPair('a', 'b')").is_err());
        assert!(parse_condition_expr("A.hasNetclass('a', 'b')").is_err());
        assert!(parse_condition_expr("A.inDiffPair('')").is_err());
        assert!(parse_condition_expr("A.fromTo('U1.1', 'U2.1')").is_err());
        assert!(parse_condition_expr("A.NetName == 'unterminated").is_err());
        assert!(
            parse_condition_expr("A.NetName == 'x' @")
                .unwrap_err()
                .contains("unexpected character '@'")
        );
        assert!(parse_condition_expr("A.NetName == 'x' A.NetName == 'y'").is_err());
        assert!(
            parse_condition_expr("(_foo.bar())")
                .unwrap_err()
                .contains("unknown predicate")
        );

        // resolve_dru_layer_spec: outer on 1L/2L/4L, inner on 2L (None) vs 4L (In1, In2).
        let l1 = vec![Layer::new(LayerId(0), "F.Cu")];
        let l2 = vec![
            Layer::new(LayerId(0), "F.Cu"),
            Layer::new(LayerId(1), "B.Cu"),
        ];
        let l4 = vec![
            Layer::new(LayerId(0), "F.Cu"),
            Layer::new(LayerId(1), "In1.Cu"),
            Layer::new(LayerId(2), "In2.Cu"),
            Layer::new(LayerId(3), "B.Cu"),
        ];
        assert_eq!(resolve_dru_layer_spec("outer", &l1), Some(LayerSet::All));
        assert_eq!(resolve_dru_layer_spec("outer", &l2), Some(LayerSet::All));
        assert_eq!(
            resolve_dru_layer_spec("outer", &l4),
            Some(LayerSet::Some(vec![LayerId(0), LayerId(3)]))
        );
        assert_eq!(resolve_dru_layer_spec("inner", &l2), None);
        assert_eq!(
            resolve_dru_layer_spec("inner", &l4),
            Some(LayerSet::Some(vec![LayerId(1), LayerId(2)]))
        );

        // Full apply_kicad_dru_rules exercise:
        // - neg-only condition matches DP
        // - opt > 0 updates coupled_gap while Ignore rule with opt does not
        // - != and ! and && false branch and NetClass == / !=
        // - same LengthRule on different layers stays separate
        // - invalid bounds (negative min/opt/max, min>opt, opt>max, min>max), empty constraints,
        //   within_diff_pairs on non-skew, diff_pair_uncoupled without max, skip_rule with valid constraint.
        let nets = vec![
            Net::new(NetId(1), "USB_P"),
            Net::new(NetId(2), "USB_N"),
            Net::new(NetId(3), "DQ0"),
            Net::new(NetId(4), "DQ1"),
        ];
        let mut diff_pairs = vec![DiffPair {
            id: DiffPairId(1),
            name: "USB_".into(),
            pos: NetId(1),
            neg: NetId(2),
            trace_width: Nm::from_um(200),
            coupled_gap: Nm::from_um(150),
            via_gap: Nm::from_um(250),
            intra_pair_clearance: None,
            gap_rules: Vec::new(),
            uncoupled_rules: Vec::new(),
        }];
        let net_classes = HashMap::from([(NetId(3), vec!["DDR".to_string()])]);
        let effective_class_name = HashMap::from([(NetId(3), "DDR".to_string())]);
        let ctx = DruEvalContext {
            layers: &l4,
            nets: &nets,
            net_classes: &net_classes,
            effective_class_name: &effective_class_name,
            severities: RuleSeverities::default(),
        };

        let dru = r#"
          (version 1)
          (rule "NegOnlyOpt"
            (condition "A.NetName == 'USB_N'")
            (constraint diff_pair_gap (min 0mm) (opt 0.18mm) (max 0.25mm))
          )
          (rule "ZeroOptNoOverwrite"
            (layer "F.Cu")
            (condition "A.inDiffPair('USB')")
            (constraint diff_pair_gap (min 0mm) (opt 0mm) (max 0.25mm))
          )
          (rule "IgnoredOpt"
            (layer "B.Cu")
            (severity ignore)
            (condition "A.inDiffPair('USB')")
            (constraint diff_pair_gap (min 0.10mm) (opt 0.99mm) (max 0.99mm))
          )
          (rule "LenAll"
            (condition "A.NetClass == 'DDR' || (A.NetClass != 'DDR' && !A.inDiffPair('USB') && A.NetName != 'USB_P')")
            (constraint length (min 0mm) (opt 0mm) (max 10mm))
          )
          (rule "LenOverrideDQ0Top"
            (layer "F.Cu")
            (condition "A.NetName == 'DQ0'")
            (constraint length (min 5mm) (max 15mm))
          )
          (rule "BadCondWithValidConstraint"
            (constraint length (min 1mm))
            (condition "A.fromTo('a', 'b')")
          )
          (rule "ZeroMaxSkew"
            (condition "A.inDiffPair('USB')")
            (constraint skew (max 0mm) (within_diff_pairs))
          )
          (rule "EqOptMax"
            (layer "In1.Cu")
            (condition "A.NetName == 'DQ0'")
            (constraint length (opt 5mm) (max 5mm))
          )
          (rule "EqMinMax"
            (layer "In2.Cu")
            (condition "A.NetName == 'DQ1'")
            (constraint length (min 5mm) (max 5mm))
          )
        "#;

        let mut length_rules = Vec::new();
        let mut skew_rules = Vec::new();
        let mut warnings = Vec::new();
        assert!(apply_kicad_dru_rules(
            dru,
            &ctx,
            &mut diff_pairs,
            &mut length_rules,
            &mut skew_rules,
            &mut warnings
        ));

        // NegOnlyOpt updated coupled_gap to 0.18 mm (ZeroOptNoOverwrite with opt=0mm and
        // IgnoredOpt with severity=ignore did NOT overwrite it).
        assert_eq!(diff_pairs[0].coupled_gap, Nm::from_um(180));

        // LenAll matched ONLY DQ0 (NetId 3) and DQ1 (NetId 4), NOT USB_P/USB_N.
        // DQ0 was overridden on F.Cu so DQ0 keeps B.Cu while DQ1 has All -> 2 distinct rules.
        let len_all_rules: Vec<_> = length_rules.iter().filter(|r| r.name == "LenAll").collect();
        assert_eq!(len_all_rules.len(), 2);
        let len_all_nets: Vec<NetId> = len_all_rules
            .iter()
            .flat_map(|r| r.nets.iter().copied())
            .collect();
        assert_eq!(len_all_nets, vec![NetId(3), NetId(4)]);
        assert!(
            !length_rules
                .iter()
                .any(|r| r.name == "BadCondWithValidConstraint")
        );
        assert!(warnings.iter().any(|w| w.contains("A.fromTo")));
        assert!(skew_rules.iter().any(|r| r.name == "ZeroMaxSkew"));
        assert!(length_rules.iter().any(|r| r.name == "EqOptMax"));
        assert!(length_rules.iter().any(|r| r.name == "EqMinMax"));

        // Verify single-bound diff_pair_gap rules (min-only, opt-only, max-only) are all accepted.
        let mut single_bound_dps = vec![DiffPair {
            id: DiffPairId(1),
            name: "USB_".into(),
            pos: NetId(1),
            neg: NetId(2),
            trace_width: Nm::from_um(200),
            coupled_gap: Nm::from_um(150),
            via_gap: Nm::from_um(250),
            intra_pair_clearance: None,
            gap_rules: Vec::new(),
            uncoupled_rules: Vec::new(),
        }];
        let single_gap_dru = r#"
          (version 1)
          (rule "GapMinOnly"
            (layer "In1.Cu")
            (condition "A.inDiffPair('USB')")
            (constraint diff_pair_gap (min 0.12mm))
          )
          (rule "GapOptOnly"
            (layer "In2.Cu")
            (condition "A.inDiffPair('USB')")
            (constraint diff_pair_gap (opt 0.18mm))
          )
          (rule "GapMaxOnly"
            (layer "F.Cu")
            (condition "A.inDiffPair('USB')")
            (constraint diff_pair_gap (max 0.25mm))
          )
        "#;
        let mut sg_len = Vec::new();
        let mut sg_skew = Vec::new();
        let mut sg_warn = Vec::new();
        apply_kicad_dru_rules(
            single_gap_dru,
            &ctx,
            &mut single_bound_dps,
            &mut sg_len,
            &mut sg_skew,
            &mut sg_warn,
        );
        assert!(
            single_bound_dps[0]
                .gap_rules
                .iter()
                .any(|r| r.name == "GapMinOnly")
        );
        assert!(
            single_bound_dps[0]
                .gap_rules
                .iter()
                .any(|r| r.name == "GapOptOnly")
        );
        assert!(
            single_bound_dps[0]
                .gap_rules
                .iter()
                .any(|r| r.name == "GapMaxOnly")
        );

        // Verify all invalid-bound, empty-constraint, and bad-arg cases emit warnings and produce 0 rules.
        let bad_dru = r#"
          (version 1)
          (rule "BadBoundsAndArgs"
            (constraint length (min -1mm))
            (constraint length (opt -1mm))
            (constraint length (max -1mm))
            (constraint length (min 5mm) (opt 3mm))
            (constraint length (opt 5mm) (max 3mm))
            (constraint length (min 5mm) (max 3mm))
            (constraint diff_pair_gap)
            (constraint length)
            (constraint skew)
            (constraint diff_pair_uncoupled (min 1mm))
          )
          (rule "WithinDpOnLen"
            (condition "A.NetName == 'DQ0'")
            (constraint length (min 1mm) (within_diff_pairs))
          )
        "#;
        let mut bad_len = Vec::new();
        let mut bad_skew = Vec::new();
        let mut bad_warn = Vec::new();
        apply_kicad_dru_rules(
            bad_dru,
            &ctx,
            &mut diff_pairs,
            &mut bad_len,
            &mut bad_skew,
            &mut bad_warn,
        );
        assert_eq!(bad_len.len(), 1); // only WithinDpOnLen
        assert_eq!(bad_len[0].name, "WithinDpOnLen");
        assert!(bad_skew.is_empty());
        assert_eq!(
            bad_warn
                .iter()
                .filter(|w| w.contains("invalid negative or misordered bounds"))
                .count(),
            6
        );
        assert!(bad_warn.iter().any(|w| w.contains("within_diff_pairs")));
        assert!(bad_warn.iter().any(|w| w.contains("requires (max")));
    }
}
