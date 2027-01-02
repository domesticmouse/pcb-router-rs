#!/usr/bin/env python3
"""Compare candidate pcb-bench metrics.json against a locked baseline metrics.json.

Usage:
    python3 scripts/compare_bench_baseline.py <baseline_metrics.json> <candidate_metrics.json> [--exact]
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import sys
from pathlib import Path
from typing import Any

POUR_STAGE_PHASES = (
    "pour.stage0_fanout",
    "pour.stage1b_tune",
    "pour.stage2_initial_fill",
    "pour.stage3_stitch_and_recovery",
    "pour.stage3b_emi",
)

WIRELENGTH_TOL_MM = 0.001
EXACT_WIRELENGTH_TOL_MM = 1e-6
COUPLING_TOL_PCT = 0.1
EXACT_COUPLING_TOL_PCT = 1e-6

@dataclass(frozen=True)
class DiffPairFieldSpec:
    field: str
    label: str
    unit: str
    decimals: int
    higher_is_better: bool
    normal_tol: float
    exact_tol: float


DIFF_PAIR_QUALITY_FIELDS: tuple[DiffPairFieldSpec, ...] = (
    DiffPairFieldSpec(
        "max_intra_pair_skew_mm", "skew", "mm", 4, False, WIRELENGTH_TOL_MM, EXACT_WIRELENGTH_TOL_MM
    ),
    DiffPairFieldSpec(
        "min_diff_pair_coupling_pct", "coup", "%", 2, True, COUPLING_TOL_PCT, EXACT_COUPLING_TOL_PCT
    ),
    DiffPairFieldSpec(
        "max_group_skew_mm", "grp", "mm", 4, False, WIRELENGTH_TOL_MM, EXACT_WIRELENGTH_TOL_MM
    ),
)


def load_metrics(path: Path) -> dict[str, Any]:
    with path.open("r", encoding="utf-8") as fh:
        return json.load(fh)


def index_kicad_results(
    metrics: dict[str, Any],
) -> tuple[list[tuple[str, str]], dict[tuple[str, str], tuple[bool, dict[str, Any]]]]:
    order: list[tuple[str, str]] = []
    indexed: dict[tuple[str, str], tuple[bool, dict[str, Any]]] = {}
    for fixture in metrics.get("kicad_fixtures", []):
        fid = fixture["id"]
        fixture_expect_pass = bool(fixture.get("expect_pass", False))
        for res in fixture.get("results", []):
            key = (fid, res["engine"])
            order.append(key)
            if "expect_pass" in res and res["expect_pass"] is not None:
                expect_pass = bool(res["expect_pass"])
            else:
                expect_pass = fixture_expect_pass
            indexed[key] = (expect_pass, res)
    return order, indexed


def phase_map(result: dict[str, Any]) -> dict[str, float]:
    out: dict[str, float] = {}
    for phase in result.get("phases", []):
        out[phase["name"]] = float(phase["elapsed_ms"])
    return out


def pour_stage_ms(phases: dict[str, float]) -> float:
    return sum(phases.get(name, 0.0) for name in POUR_STAGE_PHASES)


def format_speedup(base_ms: float, cand_ms: float) -> str:
    if cand_ms <= 0.0:
        return "n/a" if base_ms <= 0.0 else "inf"
    return f"{base_ms / cand_ms:.2f}x"


def compare_metrics(
    baseline: dict[str, Any],
    candidate: dict[str, Any],
    exact: bool = False,
) -> tuple[list[str], list[str]]:
    _, base_index = index_kicad_results(baseline)
    cand_order, cand_index = index_kicad_results(candidate)

    failures: list[str] = []
    lines: list[str] = []

    if not cand_order:
        failures.append("candidate metrics.json contains no kicad_fixtures results")
        return lines, failures

    lines.append(
        f"{'fixture':<24} {'engine':<18} {'base_ms':>9} {'cand_ms':>9} {'speedup':>8} "
        f"{'base_pour':>10} {'cand_pour':>10} {'pour_spd':>8} {'status':<8}"
    )
    lines.append("-" * 112)

    agg_base_total_ms = 0.0
    agg_cand_total_ms = 0.0
    agg_base_pour_ms = 0.0
    agg_cand_pour_ms = 0.0
    agg_by_engine: dict[str, list[float]] = {}

    for key in cand_order:
        fid, engine = key
        expect_pass, cand = cand_index[key]
        if key not in base_index:
            failures.append(f"{fid}/{engine}: missing from baseline metrics.json")
            lines.append(
                f"{fid:<24} {engine:<18} {'MISSING':>9} {float(cand['elapsed_ms']):>9.2f} {'n/a':>8} "
                f"{'n/a':>10} {'n/a':>10} {'n/a':>8} {'FAIL':<8}"
            )
            continue

        _, base = base_index[key]
        pair_failures: list[str] = []

        if expect_pass:
            if not cand.get("passed", False):
                pair_failures.append("passed=false on expect_pass=true fixture")
            if int(cand.get("drc_violations", 0)) > 0:
                pair_failures.append(
                    f"drc_violations={cand['drc_violations']} > 0 on expect_pass=true fixture"
                )
            if int(cand.get("drc_warnings", 0)) > 0:
                pair_failures.append(
                    f"drc_warnings={cand['drc_warnings']} > 0 on expect_pass=true fixture"
                )

        if cand.get("error") is not None:
            pair_failures.append(f"error={cand['error']!r}")

        cand_routed = int(cand.get("routed_nets", 0))
        base_routed = int(base.get("routed_nets", 0))
        if cand_routed < base_routed:
            pair_failures.append(f"routed_nets regressed: {cand_routed} < {base_routed}")

        budget_violations = cand.get("budget_violations") or []
        if len(budget_violations) > 0:
            pair_failures.append(f"budget_violations={budget_violations!r}")

        cand_vias = int(cand.get("vias", 0))
        base_vias = int(base.get("vias", 0))
        if exact:
            if cand_vias != base_vias:
                pair_failures.append(f"vias mismatch (--exact): {cand_vias} != {base_vias}")
        else:
            if cand_vias > base_vias:
                pair_failures.append(f"vias regressed: {cand_vias} > {base_vias}")

        cand_wl = float(cand.get("wirelength_mm", 0.0))
        base_wl = float(base.get("wirelength_mm", 0.0))
        wl_diff = cand_wl - base_wl
        if exact:
            if abs(wl_diff) > EXACT_WIRELENGTH_TOL_MM:
                pair_failures.append(
                    f"wirelength_mm mismatch (--exact): {cand_wl:.6f} vs {base_wl:.6f} (diff={wl_diff:+.6f})"
                )
        else:
            if cand_wl > base_wl + WIRELENGTH_TOL_MM:
                pair_failures.append(
                    f"wirelength_mm regressed: {cand_wl:.3f} > {base_wl:.3f} + {WIRELENGTH_TOL_MM:.3f}"
                )

        dp_deltas: list[str] = []
        for spec in DIFF_PAIR_QUALITY_FIELDS:
            b_raw = base.get(spec.field)
            c_raw = cand.get(spec.field)
            if b_raw is None and c_raw is None:
                continue
            dec = spec.decimals
            if b_raw is None:
                c_val = float(c_raw)
                dp_deltas.append(f"{spec.label}: n/a->{c_val:.{dec}f}{spec.unit}")
                continue
            b_val = float(b_raw)
            if c_raw is None:
                dp_deltas.append(f"{spec.label}: {b_val:.{dec}f}{spec.unit}->n/a")
                pair_failures.append(
                    f"{spec.field} regressed: null (was {b_val:.{dec}f}{spec.unit})"
                )
                continue
            c_val = float(c_raw)
            diff = c_val - b_val
            if spec.unit == "%":
                dp_deltas.append(
                    f"{spec.label}: {b_val:.{dec}f}%->{c_val:.{dec}f}% ({diff:+.{dec}f}%)"
                )
            else:
                dp_deltas.append(
                    f"{spec.label}: {b_val:.{dec}f}->{c_val:.{dec}f} ({diff:+.{dec}f}{spec.unit})"
                )
            if exact:
                if abs(diff) > spec.exact_tol:
                    pair_failures.append(
                        f"{spec.field} mismatch (--exact): {c_val:.6f} vs {b_val:.6f} (diff={diff:+.6f})"
                    )
            elif spec.higher_is_better:
                if c_val < b_val - spec.normal_tol:
                    pair_failures.append(
                        f"{spec.field} regressed: {c_val:.{dec}f}{spec.unit} < {b_val:.{dec}f}{spec.unit} - {spec.normal_tol:.{dec}f}{spec.unit}"
                    )
            else:
                if c_val > b_val + spec.normal_tol:
                    pair_failures.append(
                        f"{spec.field} regressed: {c_val:.{dec}f}{spec.unit} > {b_val:.{dec}f}{spec.unit} + {spec.normal_tol:.{dec}f}{spec.unit}"
                    )

        for msg in pair_failures:
            failures.append(f"{fid}/{engine}: {msg}")

        base_ms = float(base.get("elapsed_ms", 0.0))
        cand_ms = float(cand.get("elapsed_ms", 0.0))
        base_phases = phase_map(base)
        cand_phases = phase_map(cand)
        b_pour = pour_stage_ms(base_phases)
        c_pour = pour_stage_ms(cand_phases)

        agg_base_total_ms += base_ms
        agg_cand_total_ms += cand_ms
        agg_base_pour_ms += b_pour
        agg_cand_pour_ms += c_pour
        totals = agg_by_engine.setdefault(engine, [0.0, 0.0, 0.0, 0.0])
        totals[0] += base_ms
        totals[1] += cand_ms
        totals[2] += b_pour
        totals[3] += c_pour

        status = "FAIL" if pair_failures else "OK"
        lines.append(
            f"{fid:<24} {engine:<18} {base_ms:>9.2f} {cand_ms:>9.2f} {format_speedup(base_ms, cand_ms):>8} "
            f"{b_pour:>10.2f} {c_pour:>10.2f} {format_speedup(b_pour, c_pour):>8} {status:<8}"
        )

        ordered_phase_names: list[str] = []
        for p in base.get("phases", []):
            if p["name"] not in ordered_phase_names:
                ordered_phase_names.append(p["name"])
        for p in cand.get("phases", []):
            if p["name"] not in ordered_phase_names:
                ordered_phase_names.append(p["name"])
        if ordered_phase_names:
            deltas = []
            for pname in ordered_phase_names:
                b_val = base_phases.get(pname, 0.0)
                c_val = cand_phases.get(pname, 0.0)
                deltas.append(f"{pname}: {b_val:.2f}->{c_val:.2f} ({c_val - b_val:+.2f}ms)")
            lines.append("    phases: " + ", ".join(deltas))

        if dp_deltas:
            lines.append("    diff_pair: " + ", ".join(dp_deltas))

    lines.append("-" * 112)
    for engine, (b_tot, c_tot, b_p, c_p) in agg_by_engine.items():
        lines.append(
            f"{'ENGINE TOTAL':<24} {engine:<18} {b_tot:>9.2f} {c_tot:>9.2f} {format_speedup(b_tot, c_tot):>8} "
            f"{b_p:>10.2f} {c_p:>10.2f} {format_speedup(b_p, c_p):>8}"
        )
    lines.append(
        f"{'ALL MATCHED':<24} {'(all)':<18} {agg_base_total_ms:>9.2f} {agg_cand_total_ms:>9.2f} "
        f"{format_speedup(agg_base_total_ms, agg_cand_total_ms):>8} "
        f"{agg_base_pour_ms:>10.2f} {agg_cand_pour_ms:>10.2f} "
        f"{format_speedup(agg_base_pour_ms, agg_cand_pour_ms):>8}"
    )

    return lines, failures


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Compare candidate pcb-bench metrics.json against a locked baseline."
    )
    parser.add_argument("baseline", type=Path, help="Path to baseline metrics.json")
    parser.add_argument("candidate", type=Path, help="Path to candidate metrics.json")
    parser.add_argument(
        "--exact",
        action="store_true",
        help="Require exact via parity and wirelength parity within 1e-6 mm.",
    )
    args = parser.parse_args(argv)

    baseline = load_metrics(args.baseline)
    candidate = load_metrics(args.candidate)
    lines, failures = compare_metrics(baseline, candidate, exact=args.exact)

    for line in lines:
        print(line)

    if failures:
        print("\nREGRESSION GATE FAILED:", file=sys.stderr)
        for failure in failures:
            print(f"  - {failure}", file=sys.stderr)
        return 1

    print("\nREGRESSION GATE PASSED.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
