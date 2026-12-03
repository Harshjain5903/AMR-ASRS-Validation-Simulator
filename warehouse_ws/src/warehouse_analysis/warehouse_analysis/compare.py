"""Paired baseline-versus-variant comparison.

Runs are paired by (scenario, seed) and a pair is used only when both runs
are valid, share a workload fingerprint and share an observation window. The
headline is the ratio of pooled rates: pooled completions over pooled
exposure, which keeps the unit of tasks per simulated hour. Uncertainty comes
from a paired bootstrap that resamples seed pairs.
"""
from __future__ import annotations

import glob
import os
import random
from typing import Any, Dict, List, Optional, Tuple

from .metrics import load_events, load_manifest, percentile, summarize


def load_runs(directory: str) -> List[Dict[str, Any]]:
    rows = []
    for manifest_path in sorted(glob.glob(os.path.join(directory, "*.manifest.json"))):
        manifest = load_manifest(manifest_path)
        events_path = manifest_path.replace(".manifest.json", ".events.jsonl")
        if not os.path.exists(events_path):
            raise FileNotFoundError("incomplete result series: missing %s" % events_path)
        rows.append(summarize(load_events(events_path), manifest))
    return rows


def relative_improvement(baseline_rate: float, variant_rate: float) -> Optional[float]:
    """Percent change; undefined for a zero baseline."""
    if baseline_rate == 0:
        return None
    return 100.0 * (variant_rate - baseline_rate) / baseline_rate


def _pooled(pairs: List[Tuple[Dict[str, Any], Dict[str, Any]]]) -> Tuple[float, float]:
    def rate(side: int) -> float:
        n = sum(p[side]["completed"] for p in pairs)
        t = sum(p[side]["window_end_ns"] - p[side]["window_start_ns"] for p in pairs) / 1e9
        return 3600.0 * n / t if t > 0 else 0.0
    return rate(0), rate(1)


def compare(baseline: List[Dict[str, Any]], variant: List[Dict[str, Any]],
            n_boot: int = 2000, seed: int = 0) -> Dict[str, Any]:
    base = {(r["scenario_id"], r["seed"]): r for r in baseline}
    var = {(r["scenario_id"], r["seed"]): r for r in variant}
    pairs, rejected = [], []
    for key in sorted(set(base) | set(var), key=lambda k: (str(k[0]), k[1] or 0)):
        b, v = base.get(key), var.get(key)
        why = None
        if b is None or v is None:
            why = "UNPAIRED"
        elif not (b["valid"] and v["valid"]):
            why = "INVALID_RUN"
        elif b["workload_fingerprint"] != v["workload_fingerprint"]:
            why = "WORKLOAD_MISMATCH"
        elif (b["window_end_ns"] - b["window_start_ns"]) != \
                (v["window_end_ns"] - v["window_start_ns"]):
            why = "WINDOW_MISMATCH"
        if why:
            rejected.append({"scenario_id": key[0], "seed": key[1], "reason": why})
        else:
            pairs.append((b, v))

    def block(group: List[Tuple[Dict[str, Any], Dict[str, Any]]]) -> Dict[str, Any]:
        if not group:
            return {"pairs": 0}
        rb, rv = _pooled(group)
        per_pair = [relative_improvement(b["throughput_per_sim_hour"],
                                         v["throughput_per_sim_hour"]) for b, v in group]
        per_pair = [p for p in per_pair if p is not None]
        diffs = [v["throughput_per_sim_hour"] - b["throughput_per_sim_hour"]
                 for b, v in group]
        rng = random.Random(seed)
        boots_ratio, boots_diff = [], []
        for _ in range(n_boot if len(group) > 1 else 0):
            sample = [group[rng.randrange(len(group))] for _ in group]
            sb, sv = _pooled(sample)
            if sb > 0:
                boots_ratio.append(100.0 * (sv - sb) / sb)
            boots_diff.append(sv - sb)

        def med(side: int, key: str) -> Optional[float]:
            vals = [p[side][key] for p in group if p[side][key] is not None]
            return round(sum(vals) / len(vals), 3) if vals else None

        return {
            "pairs": len(group),
            "baseline_rate_per_sim_hour": round(rb, 3),
            "variant_rate_per_sim_hour": round(rv, 3),
            "absolute_change_per_sim_hour": round(rv - rb, 3),
            "relative_improvement_pct": None if rb == 0 else round(
                relative_improvement(rb, rv), 2),
            "headline": "ratio_of_pooled_rates",
            "mean_per_pair_pct": round(sum(per_pair) / len(per_pair), 2) if per_pair else None,
            "pairs_improved": sum(1 for d in diffs if d > 0),
            "pairs_worse": sum(1 for d in diffs if d < 0),
            "ci95_relative_pct": [round(percentile(boots_ratio, 0.025), 2),
                                  round(percentile(boots_ratio, 0.975), 2)]
            if boots_ratio else None,
            "ci95_absolute_per_sim_hour": [round(percentile(boots_diff, 0.025), 2),
                                           round(percentile(boots_diff, 0.975), 2)]
            if boots_diff else None,
            "bootstrap": {"method": "paired, resampling seed pairs",
                          "resamples": len(boots_ratio), "rng_seed": seed},
            "baseline_mean_median_cycle_s": med(0, "median_cycle_s"),
            "variant_mean_median_cycle_s": med(1, "median_cycle_s"),
            "baseline_mean_p95_cycle_s": med(0, "p95_cycle_s"),
            "variant_mean_p95_cycle_s": med(1, "p95_cycle_s"),
            "baseline_completion_fraction": med(0, "completion_fraction"),
            "variant_completion_fraction": med(1, "completion_fraction"),
            "baseline_failures": sum(sum(p[0]["failure_counts"].values()) for p in group),
            "variant_failures": sum(sum(p[1]["failure_counts"].values()) for p in group),
            "baseline_deadlocks": sum(p[0]["deadlocks_detected"] for p in group),
            "variant_deadlocks": sum(p[1]["deadlocks_detected"] for p in group),
            "baseline_unfinished": sum(p[0]["unfinished_in_cohort"] for p in group),
            "variant_unfinished": sum(p[1]["unfinished_in_cohort"] for p in group),
            "baseline_max_open_task_age_s": max(p[0]["max_open_task_age_s"] for p in group),
            "variant_max_open_task_age_s": max(p[1]["max_open_task_age_s"] for p in group),
        }

    by_scenario: Dict[str, List] = {}
    for b, v in pairs:
        by_scenario.setdefault(b["scenario_id"], []).append((b, v))
    return {
        "baseline_policy": baseline[0]["policy_id"] if baseline else None,
        "variant_policy": variant[0]["policy_id"] if variant else None,
        "rejected_pairs": rejected,
        "per_scenario": {name: block(group) for name, group in sorted(by_scenario.items())},
        "combined": block(pairs),
        "combined_note": "equal weight per run across the listed scenarios",
    }
