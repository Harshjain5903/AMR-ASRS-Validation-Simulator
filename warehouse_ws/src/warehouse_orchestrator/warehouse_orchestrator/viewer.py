"""Record a headless run and write a self-contained HTML replay.

The replay is a view of what the kinematic backend and orchestrator did: robot
poses and states are sampled from the run at a fixed simulated interval, and
the event feed comes from the same structured log the analysis uses. The page
embeds its data, so it opens from disk with no server.
"""
from __future__ import annotations

import json
import os
from typing import Any, Dict, List

from warehouse_scenarios import Scenario

from . import task_fsm as fsm
from .engine import HeadlessEngine
from .ledger import station_owner
from .policy import Policy

STATUSES = ("Idle", "Moving", "Waiting for path", "At station", "Recovering",
            "No route", "Stopped", "Parking", "Retreating", "Held")

# event -> (category, phrase). Categories drive colour and timeline marks.
_FEED = {
    "TASK_RELEASED": ("task", "released"),
    "TASK_ASSIGNED": ("task", "assigned"),
    "PICKUP_COMMITTED": ("task", "picked up"),
    "DROPOFF_COMMITTED": ("task", "dropped off"),
    "TASK_COMPLETED": ("done", "completed"),
    "TASK_FAILED": ("fail", "failed"),
    "TASK_BLOCKED": ("warn", "blocked"),
    "DESTINATION_DIVERTED": ("warn", "diverted"),
    "EDGE_BLOCKED": ("fault", "path blocked"),
    "EDGE_UNBLOCKED": ("ok", "path reopened"),
    "ROUTE_REPLANNED": ("warn", "replanned route"),
    "ROUTE_UNAVAILABLE": ("fail", "no route"),
    "GRANT_REVOKED": ("warn", "grant revoked"),
    "NAV_GOAL_FAILED": ("fail", "navigation failed"),
    "NAV_STALL_DETECTED": ("fail", "stalled"),
    "RECOVERY_STARTED": ("warn", "recovering"),
    "RETRY_STARTED": ("warn", "retrying"),
    "DEADLOCK_DETECTED": ("fault", "deadlock detected"),
    "DEADLOCK_RECOVERY_STARTED": ("warn", "retreating to break deadlock"),
    "DEADLOCK_RESOLVED": ("ok", "deadlock resolved"),
    "DEADLOCK_UNRESOLVED": ("fail", "deadlock unresolved"),
    "STOP_ASSERTED": ("fault", "stop asserted"),
    "STOP_CLEARED": ("warn", "stop cleared, waiting for resume"),
    "STOP_RESUMED": ("ok", "resumed"),
    "STOP_RESUME_REJECTED": ("warn", "resume rejected"),
    "STATION_UPDATE_REJECTED": ("fail", "invalid station update rejected"),
    "DUPLICATE_TRANSFER_ACK": ("warn", "duplicate acknowledgment ignored"),
    "ACK_TIMEOUT_RECONCILED": ("warn", "lost acknowledgment reconciled"),
    "STALE_RESULT_IGNORED": ("warn", "stale result ignored"),
    "EPOCH_REJECTED": ("warn", "prior-run message rejected"),
    "STATION_ONLINE": ("ok", "station online"),
    "FAULT_INJECTED": ("fault", "fault injected"),
    "ODOM_STALE": ("warn", "odometry stale"),
    "MEASUREMENT_WINDOW_STARTED": ("info", "measurement window started"),
    "MEASUREMENT_WINDOW_ENDED": ("info", "measurement window ended"),
}
_SUBJECT = ("task_id", "robot_id", "station_id", "edge_id")


def _status(robot) -> int:
    if robot.stop:
        return 6
    mode = robot.mode
    if mode == "RECOVERY":
        return 4
    if mode == "NOROUTE":
        return 5
    if mode == "HOLD":
        return 9
    if mode == "STATION":
        return 3
    if robot.wait_since is not None:
        return 2
    if mode in ("NAV", "PLAN"):
        return {"PARK": 7, "RETREAT": 8}.get(robot.purpose, 1)
    return 0


def _feed(events: List[Dict[str, Any]], ready_ns: int) -> List[List[Any]]:
    out = []
    for e in events:
        spec = _FEED.get(e["event"])
        if spec is None:
            continue
        category, phrase = spec
        who = [str(e[k]) for k in _SUBJECT if e.get(k)]
        if e["event"] == "FAULT_INJECTED":
            phrase = "fault injected: %s" % e.get("kind", "")
            who = [str(v) for k, v in sorted((e.get("params") or {}).items())
                   if k.endswith("_id")]
        text = (" ".join(who) + " " + phrase).strip()
        if e.get("reason"):
            text += " (%s)" % e["reason"]
        out.append([round((e["sim_ns"] - ready_ns) / 1e9, 2), category, text])
    return out


def record(scenario: Scenario, policy: Policy, sample_s: float = 0.2,
           dt_s: float = 0.1) -> Dict[str, Any]:
    """Run the scenario and return everything the replay page needs."""
    engine = HeadlessEngine(scenario, policy, dt_s=dt_s)
    engine.start()
    orch, backend = engine.orch, engine.backend
    robot_ids = sorted(orch.robots)
    station_ids = sorted(orch.stations)
    sample_ns = int(round(sample_s * 1e9))
    frames: List[List[Any]] = []
    last_stations = last_closed = None

    def capture() -> None:
        nonlocal last_stations, last_closed
        robots = []
        for rid in robot_ids:
            body, rec = backend.robots[rid], orch.robots[rid]
            robots.append([round(body.x, 2), round(body.y, 2), round(body.yaw, 2),
                           _status(rec), 1 if rec.carrying else 0, rec.task_id or ""])
        stations = []
        for sid in station_ids:
            st = orch.stations[sid]
            stations.append([len(st.queue), len(st.active), 1 if st.online else 0,
                             len(orch.ledger.items_owned_by(station_owner(sid)))])
        closed = [sorted(orch.traffic.blocked),
                  sorted([edge, round(s, 2)] for edge, s in backend.obstacles.values())]
        states = [t.state for t in orch.tasks.values()]
        done = sum(1 for s in states if s == fsm.COMPLETED)
        failed = sum(1 for s in states if s in (fsm.FAILED, fsm.CANCELED))
        # Unchanged station and closure state is stored as null and carried
        # forward by the page, which keeps long runs small.
        frames.append([robots,
                       None if stations == last_stations else stations,
                       None if closed == last_closed else closed,
                       [done, failed, len(states) - done - failed]])
        last_stations, last_closed = stations, closed

    next_ns = engine.ready_ns
    while not engine.finished:
        if backend.now_ns >= next_ns:
            capture()
            next_ns += sample_ns
        if not engine.step():
            break
    capture()
    result = engine.result()

    from warehouse_analysis import summarize
    summary = summarize(result.events, result.manifest)
    edge_len = {e.id: e.length_m for e in scenario.edges.values()}
    return {
        "run_id": result.run_id, "scenario": scenario.scenario_id,
        "description": scenario.raw.get("description", ""),
        "policy": policy.name, "valid": result.valid, "end_reason": result.end_reason,
        "sample_s": sample_s, "statuses": STATUSES,
        "window": [(engine.t0 - engine.ready_ns) / 1e9, (engine.t1 - engine.ready_ns) / 1e9],
        "radius_m": scenario.robot_model.footprint_radius_m,
        "nodes": [[n.id, n.x, n.y, 1 if n.parking else 0]
                  for n in scenario.nodes.values()],
        "edges": [[e.id, e.a, e.b, 1 if e.directed else 0, edge_len[e.id]]
                  for e in scenario.edges.values()],
        "stations": [[s.id, s.node, s.kind, s.slots]
                     for s in (scenario.stations[i] for i in station_ids)],
        "robots": robot_ids,
        "frames": frames,
        "events": _feed(result.events, engine.ready_ns),
        "summary": {k: summary.get(k) for k in (
            "completed", "throughput_per_sim_hour", "median_cycle_s", "p95_cycle_s",
            "total_retries", "deadlocks_detected", "route_replans", "failure_counts")},
    }


def write_replay(scenario: Scenario, policy: Policy, path: str,
                 sample_s: float = 0.2, dt_s: float = 0.1) -> Dict[str, Any]:
    data = record(scenario, policy, sample_s, dt_s)
    template_path = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                 "viewer_template.html")
    with open(template_path, "r", encoding="utf-8") as fh:
        template = fh.read()
    payload = json.dumps(data, separators=(",", ":")).replace("</", "<\\/")
    directory = os.path.dirname(os.path.abspath(path))
    os.makedirs(directory, exist_ok=True)
    with open(path, "w", encoding="utf-8") as fh:
        fh.write(template.replace("/*__REPLAY_DATA__*/null", payload))
    return data


def default_path(out_dir: str, scenario: Scenario, policy: Policy) -> str:
    return os.path.join(out_dir, "%s_seed%d_%s.replay.html"
                        % (scenario.scenario_id, scenario.seed, policy.name))

