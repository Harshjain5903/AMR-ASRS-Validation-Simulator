"""Command line entry point for headless runs and analysis."""
from __future__ import annotations

import argparse
import json
import sys
from typing import List, Optional

from warehouse_scenarios import (ScenarioError, load_scenario, load_strict,
                                 scenario_from_document, validate_world)
from warehouse_scenarios.generate import PROFILES, make_benchmark

from .engine import run_scenario
from .policy import PRESETS, get_policy


def _load(path: str):
    try:
        return load_scenario(path)
    except ScenarioError as exc:
        print("scenario rejected:", file=sys.stderr)
        for issue in exc.issues:
            print("  %s" % issue, file=sys.stderr)
        return None


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(prog="warehouse-sim", description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)

    p = sub.add_parser("validate", help="validate a scenario document")
    p.add_argument("scenario")
    p.add_argument("--world", help="SDF world to check against the graph")

    p = sub.add_parser("run", help="run a scenario headless")
    p.add_argument("scenario")
    p.add_argument("--policy", default="baseline", choices=sorted(PRESETS))
    p.add_argument("--out", default="runs")
    p.add_argument("--dt", type=float, default=0.1)
    p.add_argument("--check-invariants", action="store_true")

    p = sub.add_parser("view", help="run a scenario and write an animated HTML replay")
    p.add_argument("scenario")
    p.add_argument("--policy", default="baseline", choices=sorted(PRESETS))
    p.add_argument("--out", default="runs", help="directory for the replay page")
    p.add_argument("-o", "--output", help="exact path for the replay page")
    p.add_argument("--sample", type=float, default=0.2,
                   help="simulated seconds between recorded frames")
    p.add_argument("--no-open", action="store_true", help="do not open a browser")

    p = sub.add_parser("generate", help="write a seeded benchmark scenario")
    p.add_argument("--profile", default="saturated", choices=sorted(PROFILES))
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--fleet", type=int, default=4)
    p.add_argument("-o", "--output", required=True)

    p = sub.add_parser("analyze", help="summarise one run's event log")
    p.add_argument("events")
    p.add_argument("--manifest")

    p = sub.add_parser("compare", help="paired comparison of two result directories")
    p.add_argument("baseline_dir")
    p.add_argument("variant_dir")

    args = parser.parse_args(argv)

    if args.command == "validate":
        scenario = _load(args.scenario)
        if scenario is None:
            return 2
        if args.world:
            with open(args.world, "r", encoding="utf-8") as fh:
                issues = validate_world(scenario, fh.read())
            if issues:
                print("world disagrees with scenario:", file=sys.stderr)
                for issue in issues:
                    print("  %s" % issue, file=sys.stderr)
                return 2
        print("ok %s hash=%s" % (scenario.scenario_id, scenario.content_hash()[:12]))
        return 0

    if args.command == "run":
        scenario = _load(args.scenario)
        if scenario is None:
            return 2
        result = run_scenario(scenario, get_policy(args.policy), args.out, dt_s=args.dt,
                              check_invariants=args.check_invariants)
        from warehouse_analysis import summarize
        summary = summarize(result.events, result.manifest)
        print(json.dumps({k: summary[k] for k in (
            "run_id", "valid", "completed", "throughput_per_sim_hour",
            "median_cycle_s", "p95_cycle_s", "total_retries", "failure_counts",
            "problems")}, indent=2))
        print("events:   %s\nmanifest: %s" % (result.events_path, result.manifest_path))
        return 0 if result.valid else 1

    if args.command == "view":
        scenario = _load(args.scenario)
        if scenario is None:
            return 2
        from .viewer import default_path, write_replay
        policy = get_policy(args.policy)
        path = args.output or default_path(args.out, scenario, policy)
        data = write_replay(scenario, policy, path, sample_s=args.sample)
        print("replay: %s (%d frames, %d events, valid=%s)"
              % (path, len(data["frames"]), len(data["events"]), data["valid"]))
        if not args.no_open:
            import pathlib
            import webbrowser
            # as_uri() percent-encodes spaces and other characters in the path
            webbrowser.open(pathlib.Path(path).resolve().as_uri())
        return 0

    if args.command == "generate":
        doc = make_benchmark(args.seed, args.profile, args.fleet)
        scenario_from_document(load_strict(json.dumps(doc)))  # must validate
        with open(args.output, "w", encoding="utf-8") as fh:
            json.dump(doc, fh, indent=1)
        print("wrote %s (%d tasks, %d faults)" % (args.output, len(doc["tasks"]),
                                                  len(doc["faults"])))
        return 0

    if args.command == "analyze":
        from warehouse_analysis import load_events, load_manifest, summarize
        manifest = load_manifest(args.manifest) if args.manifest else None
        print(json.dumps(summarize(load_events(args.events), manifest), indent=2))
        return 0

    if args.command == "compare":
        from warehouse_analysis import compare, load_runs
        print(json.dumps(compare(load_runs(args.baseline_dir),
                                 load_runs(args.variant_dir)), indent=2))
        return 0
    return 2


if __name__ == "__main__":
    sys.exit(main())
