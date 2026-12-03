"""Headless scenario runner: schedule, clock discipline, manifest, teardown.

Simulated time comes from the backend clock and drives releases, faults,
service times, progress deadlines and the KPI window. Monotonic wall time is
used only for the external watchdog and the real-time factor.
"""
from __future__ import annotations

import json
import os
import platform
import subprocess
import time
from dataclasses import dataclass
from typing import Any, Dict, List, Optional

from warehouse_scenarios.model import Scenario, s_to_ns
from warehouse_scenarios.schedule import ScheduleItem, build_schedule

from . import __version__
from . import task_fsm as fsm
from .events import EventLog
from .kinematic_backend import KinematicBackend
from .messages import (SUCCEEDED, EdgeBlock, EdgeUnblock, NavResult,
                       StationAvailability, StopAssert, StopClear, StopResume,
                       TaskCancel, TaskRelease)
from .orchestrator import Orchestrator
from .policy import Policy

_COMMIT: Optional[str] = None
_COMMIT_READ = False


def source_commit() -> Optional[str]:
    global _COMMIT, _COMMIT_READ
    if not _COMMIT_READ:
        _COMMIT_READ = True
        try:
            _COMMIT = subprocess.check_output(
                ["git", "rev-parse", "HEAD"], stderr=subprocess.DEVNULL,
                cwd=os.path.dirname(os.path.abspath(__file__))).decode().strip()
        except Exception:
            _COMMIT = None
    return _COMMIT


@dataclass
class RunResult:
    run_id: str
    valid: bool
    end_reason: str
    manifest: Dict[str, Any]
    events: List[Dict[str, Any]]
    events_path: Optional[str]
    manifest_path: Optional[str]
    orchestrator: Orchestrator


class HeadlessEngine:
    def __init__(self, scenario: Scenario, policy: Policy,
                 out_dir: Optional[str] = None, run_id: Optional[str] = None,
                 dt_s: float = 0.1, check_invariants: bool = False,
                 wall_watchdog_s: float = 15.0, backend=None,
                 keep_events: bool = True, run_epoch: int = 1):
        self.scenario = scenario
        self.policy = policy
        self.run_id = run_id or "%s_seed%d_%s" % (scenario.scenario_id, scenario.seed,
                                                  policy.name)
        self.out_dir = out_dir
        self.events_path = self.manifest_path = None
        if out_dir:
            os.makedirs(out_dir, exist_ok=True)
            self.events_path = os.path.join(out_dir, self.run_id + ".events.jsonl")
            self.manifest_path = os.path.join(out_dir, self.run_id + ".manifest.json")
        self.log = EventLog(self.run_id, self.events_path, keep_events)
        self.backend = backend or KinematicBackend(scenario, dt_s, run_epoch)
        self.dt_s = dt_s
        self.orch = Orchestrator(scenario, policy, self.backend, self.log,
                                 self.run_id, run_epoch)
        self.check = check_invariants
        self.wall_watchdog_s = wall_watchdog_s
        self.schedule: List[ScheduleItem] = []
        self._next = 0
        self.started = self.finished = False
        self.valid = True
        self.end_reason: Optional[str] = None
        self.ready_ns = 0
        self.t0 = self.t1 = 0
        self._win_started = self._win_ended = False
        self._wall_start = self._wall_last_advance = 0.0
        self.manifest: Dict[str, Any] = {}

    # ----------------------------------------------------------- lifecycle
    def start(self) -> bool:
        self.started = True
        self._wall_start = self._wall_last_advance = time.monotonic()
        ok, reason = self.backend.ready()
        self.orch.now = self.backend.now_ns
        if not ok:
            self._finish("NOT_READY:%s" % reason, valid=False)
            return False
        # Application-level readiness barrier; its timestamp anchors the run.
        self.ready_ns = self.backend.now_ns
        m = self.scenario.measurement
        self.t0 = self.ready_ns + s_to_ns(m.warmup_s)
        self.t1 = self.t0 + s_to_ns(m.window_s)
        self.schedule = build_schedule(self.scenario, self.ready_ns)
        self.log.emit(self.ready_ns, "RUN_READY", scenario_id=self.scenario.scenario_id,
                      policy=self.policy.name, robots=sorted(self.orch.robots),
                      run_epoch=self.orch.run_epoch)
        return True

    def step(self) -> bool:
        if self.finished:
            return False
        now = self.backend.now_ns
        self.orch.now = now
        while self._next < len(self.schedule) and self.schedule[self._next].at_ns <= now:
            self._apply(self.schedule[self._next])
            self._next += 1
        if not self._win_started and now >= self.t0:
            self._win_started = True
            self.log.emit(now, "MEASUREMENT_WINDOW_STARTED", window_start_ns=self.t0,
                          window_end_ns=self.t1)
        if not self._win_ended and now >= self.t1:
            self._win_ended = True
            self.log.emit(now, "MEASUREMENT_WINDOW_ENDED", window_start_ns=self.t0,
                          window_end_ns=self.t1, completed_total=len(self.orch.completed))
            if not self.scenario.measurement.drain:
                self._finish("FIXED_HORIZON")
                return False
        if self._win_ended:
            released = len(self.orch.tasks) == len(self.scenario.tasks)
            if released and all(t.state in fsm.TERMINAL for t in self.orch.tasks.values()):
                self._finish("DRAINED")
                return False
            if now >= self.t1 + s_to_ns(self.scenario.measurement.drain_timeout_s):
                self._finish("DRAIN_TIMEOUT")
                return False
        self.orch.tick(now)
        if self.check:
            self.orch.check_invariants()
        if self.orch.invalid_reason:
            self._finish(self.orch.invalid_reason, valid=False)
            return False
        observations = self.backend.step()
        if self.backend.now_ns == now:
            # Simulated durations do not advance; only wall time can notice.
            if time.monotonic() - self._wall_last_advance > self.wall_watchdog_s:
                self._finish("CLOCK_STALLED", valid=False)
                return False
            time.sleep(0.001)
        else:
            self._wall_last_advance = time.monotonic()
        for obs in observations:
            self.orch.submit(obs)
        return True

    def run_until(self, t_s: float) -> None:
        if not self.started:
            self.start()
        limit = self.ready_ns + s_to_ns(t_s)
        while not self.finished and self.backend.now_ns < limit:
            if not self.step():
                break

    def run(self) -> RunResult:
        if not self.started:
            self.start()
        while self.step():
            pass
        return self.result()

    def result(self) -> RunResult:
        if not self.finished:
            self._finish("STOPPED_BY_HARNESS")
        return RunResult(self.run_id, self.valid, self.end_reason, self.manifest,
                         self.log.events, self.events_path, self.manifest_path, self.orch)

    def inject(self, message: object) -> None:
        """Test hook: place a message on the orchestrator queue."""
        self.orch.submit(message)

    # ------------------------------------------------------------ schedule
    def _apply(self, item: ScheduleItem) -> None:
        a, p = item.action, item.payload
        orch, backend = self.orch, self.backend
        if a == "release":
            orch.submit(TaskRelease(p["task_id"]))
            return
        clear = a.endswith(":clear") or a == "stop:resume"
        note = {k: v for k, v in p.items() if k != "fault_id"}
        self.log.emit(self.backend.now_ns, "FAULT_CLEARED" if clear else "FAULT_INJECTED",
                      fault_id=p["fault_id"], kind=a.split(":")[0],
                      action=a if clear else None, params=note)
        hook = lambda name: getattr(backend, name, None)  # noqa: E731
        unsupported = False
        if a == "edge_block":
            orch.submit(EdgeBlock(p["edge_id"]))
        elif a == "edge_block:clear":
            orch.submit(EdgeUnblock(p["edge_id"]))
        elif a == "edge_obstacle" and hook("place_obstacle"):
            backend.place_obstacle(p["fault_id"], p["edge_id"], p.get("position", 0.5))
        elif a == "edge_obstacle:clear" and hook("remove_obstacle"):
            backend.remove_obstacle(p["fault_id"])
        elif a == "station_offline":
            orch.submit(StationAvailability(p["station_id"], False))
        elif a == "station_offline:clear":
            orch.submit(StationAvailability(p["station_id"], True))
        elif a == "nav_abort" and hook("inject_abort"):
            backend.inject_abort(p["robot_id"])
        elif a == "nav_reject" and hook("inject_reject"):
            backend.inject_reject(p["robot_id"], p.get("count", 1))
        elif a == "nav_stall" and hook("inject_stall"):
            backend.inject_stall(p["robot_id"], p["duration_s"])
        elif a == "odom_dropout" and hook("inject_odom_dropout"):
            backend.inject_odom_dropout(p["robot_id"], p["duration_s"])
        elif a == "ack_lost":
            orch.stations[p["station_id"]].ack_lost_armed += 1
        elif a == "ack_duplicate":
            orch.stations[p["station_id"]].ack_duplicate_armed += 1
        elif a == "invalid_station_update":
            crafted = orch.craft_invalid_update(p["variant"], p.get("station_id"))
            if crafted is None:
                self.log.emit(self.backend.now_ns, "FAULT_SKIPPED", fault_id=p["fault_id"],
                              reason="NO_TRANSFER_IN_SERVICE")
            else:
                orch.submit(crafted)
        elif a == "stale_nav_result":
            robot = orch.robots[p["robot_id"]]
            gen = max(robot.goal_gen - 1, 0)
            orch.submit(NavResult(robot.id, "%s-g%d" % (robot.id, gen), gen, SUCCEEDED,
                                  orch.run_epoch, "INJECTED_STALE"))
        elif a == "prior_epoch_result":
            robot = orch.robots[p["robot_id"]]
            goal_id = robot.goal.goal_id if robot.goal else "%s-g%d" % (robot.id, robot.goal_gen)
            orch.submit(NavResult(robot.id, goal_id, robot.goal_gen, SUCCEEDED,
                                  orch.run_epoch - 1, "INJECTED_PRIOR_EPOCH"))
        elif a == "stop":
            orch.submit(StopAssert(p.get("scope", "all"), p.get("reason", "SCHEDULED_STOP")))
        elif a == "stop:clear":
            orch.submit(StopClear(p.get("scope", "all")))
        elif a == "stop:resume":
            orch.submit(StopResume(p.get("scope", "all")))
        elif a == "task_cancel":
            orch.submit(TaskCancel(p["task_id"]))
        elif a == "clock_stall" and hook("freeze_clock"):
            backend.freeze_clock()
        else:
            unsupported = True
        if unsupported:
            self.log.emit(self.backend.now_ns, "FAULT_UNSUPPORTED", fault_id=p["fault_id"],
                          kind=a)

    # ------------------------------------------------------------ teardown
    def _finish(self, reason: str, valid: bool = True) -> None:
        self.finished = True
        self.valid = self.valid and valid
        self.end_reason = reason
        now = self.backend.now_ns
        wall = max(time.monotonic() - self._wall_start, 1e-9)
        self.log.emit(now, "RUN_ENDED", reason=reason,
                      status="OK" if self.valid else "INVALID_RUN")
        unfinished = {t.id: t.state for t in self.orch.tasks.values()
                      if t.state not in fsm.TERMINAL}
        self.manifest = {
            "run_id": self.run_id,
            "scenario_id": self.scenario.scenario_id,
            "schema_version": self.scenario.raw.get("schema_version"),
            "scenario_hash": self.scenario.content_hash(),
            "workload_fingerprint": self.scenario.workload_fingerprint(),
            "world_hash": None,
            "seed": self.scenario.seed,
            "stations": {s.id: s.slots for s in self.scenario.stations.values()},
            "fleet": len(self.scenario.robots),
            "seed_substreams": ["arrivals", "mix", "destinations", "faults"],
            "policy_id": self.policy.name,
            "policy": self.policy.to_dict(),
            "source_commit": source_commit(),
            "software": {"warehouse_orchestrator": __version__,
                         "python": platform.python_version(),
                         "backend": type(self.backend).__name__},
            "clock_source": "backend_sim_clock",
            "timestep_s": self.dt_s,
            "run_epoch": self.orch.run_epoch,
            "ready_ns": self.ready_ns,
            "window_start_ns": self.t0,
            "window_end_ns": self.t1,
            "end_ns": now,
            "valid": self.valid,
            "end_reason": reason,
            "unfinished_at_end": unfinished,
            "reconciliation_items": self.orch.reconciliation,
            "wall_seconds": round(wall, 4),
            "real_time_factor": round(((now - self.ready_ns) / 1e9) / wall, 2),
        }
        self.log.flush()
        self.log.close()
        if self.manifest_path:
            with open(self.manifest_path, "w", encoding="utf-8") as fh:
                json.dump(self.manifest, fh, indent=2, sort_keys=True)


def run_scenario(scenario: Scenario, policy: Policy, out_dir: Optional[str] = None,
                 **kwargs: Any) -> RunResult:
    return HeadlessEngine(scenario, policy, out_dir, **kwargs).run()
