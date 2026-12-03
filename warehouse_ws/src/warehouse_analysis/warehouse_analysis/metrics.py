"""Offline analysis of a run's JSON Lines event log.

Deliberately independent of the runtime: it re-derives every number from the
recorded events and carries its own copy of the legal transition table, so it
can audit a run rather than repeat the runtime's opinion of itself.

Definitions
  throughput        3600 * N / T, unique completions in the half-open window
                    [t0, t1) per simulated hour
  cycle time        completion minus release, simulated seconds
  execution time    completion minus assignment
  percentile        linear interpolation between closest ranks (type 7)
"""
from __future__ import annotations

import hashlib
import json
from typing import Any, Dict, Iterable, List, Optional, Tuple

PERCENTILE_METHOD = "linear_interpolation_type7"

_END = ("FAILED", "CANCELED")
LEGAL = {
    None: ("RELEASED",),
    "RELEASED": ("ASSIGNED",) + _END,
    "ASSIGNED": ("TO_PICKUP", "RECOVERING") + _END,
    "TO_PICKUP": ("PICKUP_QUEUE", "RECOVERING") + _END,
    "PICKUP_QUEUE": ("PICKING",) + _END,
    "PICKING": ("CARRYING", "FAILED"),
    "CARRYING": ("TO_DROPOFF",) + _END,
    "TO_DROPOFF": ("DROPOFF_QUEUE", "RECOVERING") + _END,
    "DROPOFF_QUEUE": ("DROPPING", "TO_DROPOFF") + _END,
    "DROPPING": ("COMPLETED", "FAILED"),
    "RECOVERING": ("TO_PICKUP", "TO_DROPOFF") + _END,
    "COMPLETED": (), "FAILED": (), "CANCELED": (),
}
TERMINAL = ("COMPLETED", "FAILED", "CANCELED")

# task state -> exclusive cycle-time bucket
BUCKET = {
    "RELEASED": "dispatch_wait_s", "ASSIGNED": "dispatch_wait_s",
    "TO_PICKUP": "travel_to_pickup_s", "PICKUP_QUEUE": "pickup_queue_s",
    "PICKING": "pickup_service_s", "CARRYING": "loaded_travel_s",
    "TO_DROPOFF": "loaded_travel_s", "DROPOFF_QUEUE": "drop_queue_s",
    "DROPPING": "drop_service_s", "RECOVERING": "recovery_s",
}
BUCKETS = ("dispatch_wait_s", "travel_to_pickup_s", "pickup_queue_s",
           "pickup_service_s", "loaded_travel_s", "drop_queue_s",
           "drop_service_s", "recovery_s", "traffic_wait_s", "station_wait_s")


def load_events(path: str) -> List[Dict[str, Any]]:
    events = []
    with open(path, "r", encoding="utf-8") as fh:
        for number, line in enumerate(fh, 1):
            line = line.strip()
            if not line:
                continue
            try:
                events.append(json.loads(line))
            except json.JSONDecodeError as exc:
                raise ValueError("%s line %d is not valid JSON: %s" % (path, number, exc))
    return events


def load_manifest(path: str) -> Dict[str, Any]:
    with open(path, "r", encoding="utf-8") as fh:
        return json.load(fh)


def percentile(values: Iterable[float], q: float) -> Optional[float]:
    data = sorted(values)
    if not data:
        return None
    pos = (len(data) - 1) * q
    lo = int(pos)
    hi = min(lo + 1, len(data) - 1)
    return data[lo] + (data[hi] - data[lo]) * (pos - lo)


def check_events(events: List[Dict[str, Any]]) -> List[str]:
    """Integrity checks; an empty list means the log can be trusted for KPIs."""
    problems: List[str] = []
    if not events:
        return ["log is empty"]
    run_ids = {e.get("run_id") for e in events}
    if len(run_ids) != 1:
        problems.append("events cross run identities: %s" % sorted(map(str, run_ids)))
    last_seq, last_ns = 0, -1
    state: Dict[str, Optional[str]] = {}
    released, dropped = set(), {}
    completed: Dict[str, Dict[str, Any]] = {}
    for e in events:
        seq, ns = e.get("seq"), e.get("sim_ns")
        if seq != last_seq + 1:
            problems.append("sequence gap or reorder at seq %r after %d" % (seq, last_seq))
        if not isinstance(ns, int) or ns < last_ns:
            problems.append("timestamp moves backwards at seq %r" % seq)
        last_seq = seq if isinstance(seq, int) else last_seq
        last_ns = ns if isinstance(ns, int) else last_ns
        name, task = e.get("event"), e.get("task_id")
        if name == "TASK_RELEASED":
            released.add(task)
        elif name == "TASK_STATE":
            prev = state.get(task)
            if e["state"] not in LEGAL.get(prev, ()):
                problems.append("illegal transition %s -> %s for %s at seq %d"
                                % (prev, e["state"], task, seq))
            if e.get("prev") != prev:
                problems.append("recorded prev %r disagrees with replayed %r for %s at seq %d"
                                % (e.get("prev"), prev, task, seq))
            state[task] = e["state"]
        elif name == "DROPOFF_COMMITTED":
            dropped[task] = dropped.get(task, 0) + 1
        elif name == "TASK_COMPLETED":
            if task not in released:
                problems.append("completion without release for %s" % task)
            if task in completed:
                same = {k: v for k, v in completed[task].items() if k != "seq"} == \
                    {k: v for k, v in e.items() if k != "seq"}
                problems.append("%s duplicate completion for %s"
                                % ("identical" if same else "conflicting", task))
            else:
                completed[task] = e
    for task in completed:
        if dropped.get(task, 0) != 1:
            problems.append("task %s completed with %d destination commits"
                            % (task, dropped.get(task, 0)))
    return problems


def _window(events, manifest, window) -> Tuple[int, int]:
    if window is not None:
        return window
    if manifest and "window_start_ns" in manifest:
        return manifest["window_start_ns"], manifest["window_end_ns"]
    for e in events:
        if e["event"] == "MEASUREMENT_WINDOW_STARTED":
            return e["window_start_ns"], e["window_end_ns"]
    return events[0]["sim_ns"], events[-1]["sim_ns"]


def task_rows(events: List[Dict[str, Any]]) -> Dict[str, Dict[str, Any]]:
    """One row per task with exclusive cycle-time buckets that sum to the cycle."""
    rows: Dict[str, Dict[str, Any]] = {}
    current: Dict[str, Tuple[str, int]] = {}
    waits: Dict[str, Tuple[int, str]] = {}  # robot -> (start, task)
    end_ns = events[-1]["sim_ns"] if events else 0

    def close(task: str, ns: int) -> None:
        if task in current:
            st, since = current.pop(task)
            if st in BUCKET:
                rows[task][BUCKET[st]] += (ns - since) / 1e9

    for e in events:
        name, task, ns = e["event"], e.get("task_id"), e["sim_ns"]
        if name == "TASK_RELEASED":
            row = {"task_id": task, "kind": e.get("kind"), "source": e.get("source"),
                   "destination": e.get("destination"), "outcome": "UNFINISHED",
                   "release_ns": ns, "assign_ns": None, "complete_ns": None,
                   "robot_id": None, "station_id": None, "retries": 0, "replans": 0,
                   "failure_reason": None, "cycle_s": None, "execution_s": None}
            row.update({b: 0.0 for b in BUCKETS})
            rows[task] = row
        elif task not in rows:
            continue
        elif name == "TASK_STATE":
            close(task, ns)
            if e["state"] in TERMINAL:
                rows[task]["outcome"] = e["state"]
                if e["state"] != "COMPLETED":
                    rows[task]["failure_reason"] = e.get("reason")
                    rows[task]["end_ns"] = ns
            else:
                current[task] = (e["state"], ns)
        elif name == "TASK_ASSIGNED":
            rows[task]["assign_ns"] = ns
            rows[task]["robot_id"] = e.get("robot_id")
        elif name == "RECOVERY_STARTED":
            rows[task]["retries"] += 1
        elif name == "ROUTE_REPLANNED":
            rows[task]["replans"] += 1
        elif name == "GRANT_WAIT_STARTED":
            waits[e["robot_id"]] = (ns, task)
        elif name == "GRANT_WAIT_ENDED":
            start = waits.pop(e["robot_id"], None)
            if start and start[1] == task:
                waited = (ns - start[0]) / 1e9
                key = "station_wait_s" if e.get("reason") == "STATION_QUEUE" \
                    else "traffic_wait_s"
                rows[task][key] += waited
                rows[task]["_wait_in_" + current.get(task, ("?", 0))[0]] = \
                    rows[task].get("_wait_in_" + current.get(task, ("?", 0))[0], 0.0) + waited
        elif name == "TASK_COMPLETED":
            row = rows[task]
            if row["complete_ns"] is None:  # dedupe by stable identity
                row["complete_ns"] = ns
                row["station_id"] = e.get("station_id")
                row["cycle_s"] = (ns - row["release_ns"]) / 1e9
                if row["assign_ns"] is not None:
                    row["execution_s"] = (ns - row["assign_ns"]) / 1e9
    for task in list(current):
        close(task, end_ns)
    # waiting is a flagged sub-interval of travel: move it into its own bucket
    for row in rows.values():
        for state, bucket in (("TO_PICKUP", "travel_to_pickup_s"),
                              ("TO_DROPOFF", "loaded_travel_s")):
            waited = row.pop("_wait_in_" + state, 0.0)
            row[bucket] = max(0.0, row[bucket] - waited)
        for key in [k for k in row if k.startswith("_wait_in_")]:
            extra = row.pop(key)
            row["traffic_wait_s"] = max(0.0, row["traffic_wait_s"] - extra)
    return rows


def _overlap(a0: int, a1: int, b0: int, b1: int) -> int:
    return max(0, min(a1, b1) - max(a0, b0))


def summarize(events: List[Dict[str, Any]], manifest: Optional[Dict[str, Any]] = None,
              window: Optional[Tuple[int, int]] = None) -> Dict[str, Any]:
    """Per-run summary row (the offline analyzer output contract)."""
    manifest = manifest or {}
    t0, t1 = _window(events, manifest, window)
    span_s = (t1 - t0) / 1e9
    rows = task_rows(events)
    problems = check_events(events)
    done = [r for r in rows.values()
            if r["complete_ns"] is not None and t0 <= r["complete_ns"] < t1]
    cohort = [r for r in rows.values() if t0 <= r["release_ns"] < t1]
    unfinished = [r for r in cohort
                  if r["complete_ns"] is None or r["complete_ns"] >= t1]
    cycles = [r["cycle_s"] for r in done]
    failures: Dict[str, int] = {}
    for r in rows.values():
        if r["outcome"] in ("FAILED", "CANCELED"):
            key = "%s:%s" % (r["outcome"], r["failure_reason"])
            failures[key] = failures.get(key, 0) + 1
    attempted = [r for r in cohort if r["assign_ns"] is not None]

    busy: Dict[str, int] = {}
    open_service: Dict[str, Tuple[str, int]] = {}
    enqueued: Dict[Tuple[str, str], int] = {}
    queue: Dict[str, List[float]] = {}
    counts: Dict[str, int] = {}
    wip_ns = 0
    live: Dict[str, int] = {}
    for e in events:
        name, ns = e["event"], e["sim_ns"]
        counts[name] = counts.get(name, 0) + 1
        if name in ("PICKUP_STARTED", "DROPOFF_STARTED"):
            open_service[e["transfer_id"]] = (e["station_id"], ns)
            key = (e["station_id"], e["robot_id"])
            if key in enqueued:
                queue.setdefault(e["station_id"], []).append((ns - enqueued.pop(key)) / 1e9)
        elif name in ("PICKUP_COMMITTED", "DROPOFF_COMMITTED"):
            started = open_service.pop(e["transfer_id"], None)
            if started:
                busy[started[0]] = busy.get(started[0], 0) + _overlap(started[1], ns, t0, t1)
        elif name == "STATION_ENQUEUED":
            enqueued.setdefault((e["station_id"], e["robot_id"]), ns)
        elif name == "TASK_RELEASED":
            live[e["task_id"]] = ns
        elif name == "TASK_STATE" and e["state"] in TERMINAL:
            start = live.pop(e["task_id"], None)
            if start is not None:
                wip_ns += _overlap(start, ns, t0, t1)
    for station, started in open_service.values():
        busy[station] = busy.get(station, 0) + _overlap(started, t1, t0, t1)
    for start in live.values():
        wip_ns += _overlap(start, t1, t0, t1)
    slots = manifest.get("stations", {})
    utilization = {s: round(b / (slots.get(s, 1) * (t1 - t0)), 4)
                   for s, b in sorted(busy.items())} if t1 > t0 else {}

    def mean(key: str) -> Optional[float]:
        return round(sum(r[key] for r in done) / len(done), 4) if done else None

    open_ages = [(t1 - r["release_ns"]) / 1e9 for r in unfinished]
    canonical = json.dumps(manifest, sort_keys=True, separators=(",", ":")).encode()
    return {
        "run_id": manifest.get("run_id", events[0].get("run_id") if events else None),
        "scenario_id": manifest.get("scenario_id"),
        "policy_id": manifest.get("policy_id"),
        "seed": manifest.get("seed"),
        "valid": bool(manifest.get("valid", True)) and not problems,
        "window_start_ns": t0,
        "window_end_ns": t1,
        "completed": len(done),
        "released_in_cohort": len(cohort),
        "unfinished_in_cohort": len(unfinished),
        "throughput_per_sim_hour": round(3600.0 * len(done) / span_s, 4) if span_s > 0 else None,
        "median_cycle_s": percentile(cycles, 0.5),
        "p95_cycle_s": percentile(cycles, 0.95),
        "total_retries": sum(r["retries"] for r in rows.values()),
        "failure_counts": failures,
        "manifest_hash": hashlib.sha256(canonical).hexdigest() if manifest else None,
        # supporting detail
        "percentile_method": PERCENTILE_METHOD,
        "workload_fingerprint": manifest.get("workload_fingerprint"),
        "completion_fraction": round(1 - len(unfinished) / len(cohort), 4) if cohort else None,
        "retry_incidence": round(sum(1 for r in attempted if r["retries"]) / len(attempted), 4)
        if attempted else None,
        "mean_execution_s": round(sum(r["execution_s"] for r in done) / len(done), 4)
        if done else None,
        "mean_buckets_s": {b: mean(b) for b in BUCKETS},
        "station_utilization": utilization,
        "queue_delay_mean_s": {s: round(sum(v) / len(v), 4) for s, v in sorted(queue.items())},
        "time_weighted_wip": round(wip_ns / (t1 - t0), 4) if t1 > t0 else None,
        "max_open_task_age_s": round(max(open_ages), 3) if open_ages else 0.0,
        "deadlocks_detected": counts.get("DEADLOCK_DETECTED", 0),
        "deadlocks_unresolved": counts.get("DEADLOCK_UNRESOLVED", 0),
        "route_replans": counts.get("ROUTE_REPLANNED", 0),
        "stop_violations": counts.get("STOP_VIOLATION", 0),
        "real_time_factor": manifest.get("real_time_factor"),
        "problems": problems,
    }
