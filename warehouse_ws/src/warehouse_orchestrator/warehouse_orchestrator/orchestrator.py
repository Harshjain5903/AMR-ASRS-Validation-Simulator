"""Warehouse orchestrator: the single authority for business transitions.

Inputs are immutable messages placed on a bounded queue and applied one at a
time. The orchestrator owns task phases, assignment, station admission,
traffic grants, recovery decisions and the stop latch. The ledger owns
custody. Robot telemetry is evidence about the physical world: it can show a
robot is near a dock or at rest, but only an accepted transition here changes
a task phase, and only a committed transfer changes custody.
"""
from __future__ import annotations

import heapq
import math
from collections import deque
from dataclasses import dataclass, field
from typing import Any, Deque, Dict, List, Optional, Set, Tuple

from warehouse_scenarios.model import Scenario, TaskSpec, s_to_ns

from . import task_fsm as fsm
from .deadlock import find_cycles
from .events import EventLog
from .ledger import Ledger, robot_owner, station_owner, transfer_key
from .messages import (ABORTED, CANCELED, REJECTED, SUCCEEDED, EdgeBlock,
                       EdgeUnblock, NavResult, Odom, RobotBackend,
                       StationAvailability, StopAssert, StopClear, StopResume,
                       TaskCancel, TaskRelease, TransferCompletion)
from .monitors import SettleCheck, StopMonitor
from .planner import Planner, Route
from .policy import Policy
from .station import Station, Token
from .traffic import Traffic, edge_res, node_res

IDLE, PLAN, NAV, STATION, RECOVERY, NOROUTE, HOLD = (
    "IDLE", "PLAN", "NAV", "STATION", "RECOVERY", "NOROUTE", "HOLD")
MAX_QUEUE = 20000
DISPATCH_LOOKAHEAD = 12


class InvariantViolation(AssertionError):
    pass


@dataclass
class Goal:
    goal_id: str
    generation: int
    edge_id: str
    to_node: str
    start_node: Optional[str]   # None when the goal began mid-edge
    entered: bool


@dataclass
class TaskRec:
    spec: TaskSpec
    state: str
    release_ns: int
    deadline_ns: int
    robot: Optional[str] = None
    assign_gen: int = 0
    dest: Optional[str] = None
    token: Optional[Token] = None
    transfer_gen: Dict[str, int] = field(default_factory=lambda: {"pickup": 0, "drop": 0})
    checkpoint: Optional[str] = None
    age_flagged: bool = False
    blocked_logged: Optional[str] = None

    @property
    def id(self) -> str:
        return self.spec.id


class RobotRec:
    def __init__(self, robot_id: str, capacity: int, node: str, settle: SettleCheck):
        self.id = robot_id
        self.capacity = capacity
        self.at_node: Optional[str] = node
        self.on_edge: Optional[str] = None
        self.heading_to: Optional[str] = None
        self.goal: Optional[Goal] = None
        self.goal_gen = 0
        self.fenced: Set[str] = set()
        self.last_goal_id: Optional[str] = None
        self.route: Route = []
        self.route_rev = 0
        self.target: Optional[str] = None
        self.purpose: Optional[str] = None      # TASK | PARK | RETREAT
        self.mode = IDLE
        self.task_id: Optional[str] = None
        self.carrying: List[str] = []
        self.hold = False
        self.odom: Optional[Odom] = None
        self.odom_stale = False
        self.progress_ns = 0
        self.progress_pose: Optional[Tuple[float, float, float]] = None
        self.wait_since: Optional[int] = None
        self.wait_res: List[str] = []
        self.wait_reason: Optional[str] = None
        self.wait_station: Optional[str] = None
        self.stop: Optional[str] = None         # None | LATCHED | CLEARED
        self.stop_monitor: Optional[StopMonitor] = None
        self.attempts = 0
        self.recovery_seq = 0
        self.replans = 0
        self.settle = settle
        self.noroute_since = 0
        self.noroute_rev = -1
        self.needs_rest = False
        self.held_transfer: Optional[TransferCompletion] = None
        self.deny_reason: Optional[str] = None


class Orchestrator:
    def __init__(self, scenario: Scenario, policy: Policy, backend: RobotBackend,
                 log: EventLog, run_id: str, run_epoch: int = 1):
        self.scenario = scenario
        self.policy = policy
        self.backend = backend
        self.log = log
        self.run_id = run_id
        self.run_epoch = run_epoch
        self.now = 0
        self.planner = Planner(scenario)
        self.traffic = Traffic()
        self.ledger = Ledger(scenario.initial_inventory)
        self.stations: Dict[str, Station] = {
            sid: Station(spec, scenario) for sid, spec in scenario.stations.items()}
        self.station_by_node: Dict[str, Station] = {
            st.node: st for st in self.stations.values()}
        self.specs: Dict[str, TaskSpec] = {t.id: t for t in scenario.tasks}
        self.tasks: Dict[str, TaskRec] = {}
        self.robots: Dict[str, RobotRec] = {}
        self.footprint = scenario.robot_model.footprint_radius_m
        p = policy
        for spec in scenario.robots:
            settle = SettleCheck(p.dock_pos_tol_m, p.stop_lin_tol_mps,
                                 p.stop_ang_tol_rps, s_to_ns(p.settle_dwell_s))
            robot = RobotRec(spec.id, spec.tote_capacity, spec.start_node, settle)
            self.robots[spec.id] = robot
            self.traffic.acquire(spec.id, [node_res(spec.start_node)])
        self.queue: Deque[object] = deque()
        self.timers: List[Tuple[int, int, str, Any]] = []
        self._timer_n = 0
        self.invalid_reason: Optional[str] = None
        self.stop_epoch = 0
        self.completed: List[str] = []
        self.reconciliation: List[Dict[str, Any]] = []
        self._cycles: Dict[Tuple[str, ...], Dict[str, Any]] = {}
        self._open: Set[str] = set()          # released, not yet assigned

    # ================================================================ inputs
    def submit(self, message: object) -> None:
        if len(self.queue) >= MAX_QUEUE:
            # A missed transition would corrupt the record; invalidate the run.
            self.invalid_reason = "EVENT_QUEUE_OVERFLOW"
            return
        self.queue.append(message)

    def tick(self, now_ns: int) -> None:
        self.now = now_ns
        self._run_timers()
        self._drain()
        self._watchdogs()
        self._dispatch()
        self._station_admissions()
        self._traffic_step()
        self._deadlocks()
        self._yields()

    def emit(self, event: str, **fields: Any) -> Dict[str, Any]:
        return self.log.emit(self.now, event, **fields)

    def _timer(self, due_ns: int, kind: str, payload: Any) -> None:
        self._timer_n += 1
        heapq.heappush(self.timers, (due_ns, self._timer_n, kind, payload))

    def _run_timers(self) -> None:
        while self.timers and self.timers[0][0] <= self.now:
            _, _, kind, payload = heapq.heappop(self.timers)
            if kind == "SERVICE_DONE":
                self._service_done(payload)
            elif kind == "ACK_TIMEOUT":
                self._ack_timeout(payload)
            elif kind == "RETRY":
                self._retry(*payload)
            elif kind == "REPROBE":
                if self.traffic.blocked.get(payload) == "OBSTACLE_SUSPECTED":
                    self.traffic.unblock(payload)
                    self.emit("EDGE_UNBLOCKED", edge_id=payload, reason="REPROBE")

    def _drain(self) -> None:
        while self.queue:
            self._apply(self.queue.popleft())

    def _apply(self, m: object) -> None:
        if isinstance(m, Odom):
            self._on_odom(m)
        elif isinstance(m, NavResult):
            self._on_nav_result(m)
        elif isinstance(m, TransferCompletion):
            self._on_transfer(m)
        elif isinstance(m, TaskRelease):
            self._on_release(m)
        elif isinstance(m, TaskCancel):
            self._on_cancel(m)
        elif isinstance(m, EdgeBlock):
            self._on_edge_block(m)
        elif isinstance(m, EdgeUnblock):
            if self.traffic.unblock(m.edge_id):
                self.emit("EDGE_UNBLOCKED", edge_id=m.edge_id,
                          closure_rev=self.traffic.closure_rev)
        elif isinstance(m, StationAvailability):
            station = self.stations[m.station_id]
            if station.online != m.online:
                station.online = m.online
                self.emit("STATION_ONLINE" if m.online else "STATION_OFFLINE",
                          station_id=station.id)
        elif isinstance(m, StopAssert):
            self._on_stop_assert(m)
        elif isinstance(m, StopClear):
            self._on_stop_clear(m)
        elif isinstance(m, StopResume):
            self._on_stop_resume(m)
        else:
            self.emit("INPUT_REJECTED", reason="UNKNOWN_MESSAGE", kind=type(m).__name__)

    # ============================================================ task state
    def _set_state(self, task: TaskRec, new: str, **extra: Any) -> None:
        prev = task.state
        task.state = fsm.transition(prev, new)
        self.emit("TASK_STATE", task_id=task.id, robot_id=task.robot,
                  item_id=task.spec.item_id, prev=prev, state=new, **extra)

    def _on_release(self, m: TaskRelease) -> None:
        spec = self.specs.get(m.task_id)
        if spec is None or m.task_id in self.tasks:
            self.emit("INPUT_REJECTED", reason="UNKNOWN_OR_DUPLICATE_RELEASE",
                      task_id=m.task_id)
            return
        task = TaskRec(spec, fsm.RELEASED, self.now, 0)
        self.tasks[spec.id] = task
        self._open.add(spec.id)
        self.emit("TASK_RELEASED", task_id=spec.id, item_id=spec.item_id,
                  kind=spec.kind, source=spec.source, destination=spec.destination,
                  priority=spec.priority or None)
        self.emit("TASK_STATE", task_id=spec.id, item_id=spec.item_id, state=fsm.RELEASED)

    def _on_cancel(self, m: TaskCancel) -> None:
        task = self.tasks.get(m.task_id)
        if task is None:
            reason = "UNKNOWN_OR_UNRELEASED"
        elif task.state in fsm.TERMINAL:
            reason = "ALREADY_TERMINAL"
        elif task.state in (fsm.PICKING, fsm.DROPPING):
            reason = "TRANSFER_IN_PROGRESS"
        else:
            self._end_task(task, fsm.CANCELED, "CANCEL_REQUESTED")
            return
        self.emit("TASK_CANCEL_REJECTED", task_id=m.task_id, reason=reason)

    def _end_task(self, task: TaskRec, state: str, reason: str) -> None:
        robot = self.robots.get(task.robot) if task.robot else None
        self._set_state(task, state, reason=reason)
        self.emit("TASK_FAILED" if state == fsm.FAILED else "TASK_CANCELED",
                  task_id=task.id, robot_id=task.robot, item_id=task.spec.item_id,
                  reason=reason)
        self._open.discard(task.id)
        self.ledger.unreserve(task.spec.item_id, task.id)
        if task.dest:
            self.stations[task.dest].reserved_storage.discard(task.spec.item_id)
        if robot is None:
            return
        if robot.goal:
            self._fence(robot, "TASK_ENDED")
        self._clear_wait(robot)
        robot.task_id = None
        robot.purpose = robot.target = None
        robot.route = []
        if task.spec.item_id in robot.carrying:
            # Custody stays with the robot; the tote needs a recovery decision.
            item = {"item_id": task.spec.item_id, "custody": robot_owner(robot.id),
                    "task_id": task.id, "reason": reason}
            self.reconciliation.append(item)
            self.emit("RECONCILIATION_REQUIRED", robot_id=robot.id, **item)
            robot.hold = True
        if robot.at_node is None and robot.on_edge:
            # leave the lane before holding: finish to the nearer legal end
            robot.purpose = "PARK"
            robot.target = robot.heading_to
            robot.route = [(robot.on_edge, robot.heading_to)]
            robot.attempts = 0
            robot.mode = PLAN
        else:
            robot.mode = HOLD if robot.hold else IDLE
            if robot.hold and state == fsm.CANCELED:
                self._send_park(robot)
        self._sync_station_claims(robot)

    def _task_station(self, task: TaskRec) -> Station:
        state = task.checkpoint if task.state == fsm.RECOVERING else task.state
        if state in (fsm.ASSIGNED, fsm.TO_PICKUP, fsm.PICKUP_QUEUE, fsm.PICKING):
            return self.stations[task.spec.source]
        return self.stations[task.dest or task.spec.destination]

    # =============================================================== dispatch
    def _ready_tasks(self) -> List[TaskRec]:
        ready = []
        for task_id in sorted(self._open):
            task = self.tasks[task_id]
            blocked = None
            for dep in task.spec.depends_on:
                dep_task = self.tasks.get(dep)
                if dep_task and dep_task.state in (fsm.FAILED, fsm.CANCELED):
                    self._end_task(task, fsm.FAILED, "DEPENDENCY_FAILED")
                    blocked = "ended"
                    break
                if dep_task is None or dep_task.state != fsm.COMPLETED:
                    blocked = "DEPENDENCY_PENDING"
            if blocked == "ended":
                continue
            if blocked is None and self.ledger.owner_of(task.spec.item_id) != \
                    station_owner(task.spec.source):
                blocked = "ITEM_NOT_AT_SOURCE"
            if blocked is None and self.ledger.reserved.get(
                    task.spec.item_id, task.id) != task.id:
                blocked = "ITEM_RESERVED"
            age_s = (self.now - task.release_ns) / 1e9
            if age_s > self.policy.max_wait_flag_s and not task.age_flagged:
                task.age_flagged = True
                self.emit("TASK_AGE_FLAGGED", task_id=task.id, age_s=round(age_s, 3))
            if blocked:
                if task.blocked_logged != blocked:
                    task.blocked_logged = blocked
                    self.emit("TASK_BLOCKED", task_id=task.id, reason=blocked)
                continue
            ready.append(task)

        def order(task: TaskRec):
            level = task.spec.priority
            if self.policy.aging:
                level += int((self.now - task.release_ns) / 1e9
                             // self.policy.aging_interval_s)
            return (-level, task.release_ns, task.id)

        ready.sort(key=order)
        return ready

    def _idle_robots(self) -> List[RobotRec]:
        return [r for r in self.robots.values()
                if r.mode == IDLE and r.at_node and not r.stop and not r.hold
                and not r.odom_stale and len(r.carrying) < r.capacity]

    def _tt(self, a: str, b: str) -> float:
        return self.planner.travel_time(a, b, self.traffic.blocked,
                                        self.traffic.closure_rev)

    def _score(self, task: TaskRec, robot: RobotRec) -> float:
        """Predicted finish time for a task/robot pair, in seconds from now."""
        src = self.stations[task.spec.source]
        deadhead = self._tt(robot.at_node, src.node)
        if math.isinf(deadhead):
            return math.inf
        t = deadhead + max(0.0, src.workload_s(self.now, robot.id) - deadhead)
        t += src.spec.service_s
        best = math.inf
        for dest_id in task.spec.eligible_destinations:
            dst = self.stations[dest_id]
            if not dst.online:
                continue
            travel = self._tt(src.node, dst.node)
            arrive = t + travel
            total = arrive + max(0.0, dst.workload_s(self.now, robot.id) - arrive) \
                + dst.spec.service_s
            best = min(best, total)
        return best

    def _dispatch(self) -> None:
        if not self._open:
            return
        idle = self._idle_robots()
        if not idle:
            return
        ready = self._ready_tasks()
        if not ready:
            return
        if self.policy.assignment == "station_aware":
            pool = ready[:DISPATCH_LOOKAHEAD]
            while pool and idle:
                best = None
                for index, task in enumerate(pool):
                    age = (self.now - task.release_ns) / 1e9
                    credit = min(self.policy.aging_credit_cap_s,
                                 self.policy.aging_credit_per_s * age)
                    urgent = age > self.policy.max_wait_flag_s
                    for robot in idle:
                        score = self._score(task, robot)
                        if math.isinf(score):
                            continue
                        key = (not urgent, -task.spec.priority, score - credit,
                               index, robot.id)
                        if best is None or key < best[0]:
                            best = (key, task, robot, score)
                if best is None:
                    break
                _, task, robot, score = best
                self._assign(task, robot, score)
                pool.remove(task)
                idle.remove(robot)
        else:
            for task in ready:
                if not idle:
                    break
                src = self.stations[task.spec.source].node
                robot = min(idle, key=lambda r: (self._tt(r.at_node, src), r.id))
                if math.isinf(self._tt(robot.at_node, src)):
                    continue
                self._assign(task, robot, None)
                idle.remove(robot)

    def _assign(self, task: TaskRec, robot: RobotRec, score: Optional[float]) -> None:
        if task.robot is not None or robot.task_id is not None:
            raise InvariantViolation("double assignment %s/%s" % (task.id, robot.id))
        self._open.discard(task.id)
        task.robot = robot.id
        task.assign_gen += 1
        # execution budget: counted from assignment, so backlog is not a failure
        budget = task.spec.deadline_s if task.spec.deadline_s is not None \
            else self.policy.task_deadline_s
        task.deadline_ns = self.now + s_to_ns(budget)
        robot.task_id = task.id
        self.ledger.reserve(task.spec.item_id, task.id)
        self.emit("TASK_ASSIGNED", task_id=task.id, robot_id=robot.id,
                  item_id=task.spec.item_id, assign_gen=task.assign_gen,
                  policy=self.policy.assignment,
                  predicted_finish_s=None if score is None else round(score, 3))
        self._set_state(task, fsm.ASSIGNED)
        self._set_state(task, fsm.TO_PICKUP)
        self._set_target(robot, "TASK", self.stations[task.spec.source].node)
        self._plan(robot, None)

    def _choose_destination(self, task: TaskRec, robot: RobotRec, from_node: str,
                            exclude: Optional[str] = None) -> Optional[str]:
        options = []
        for dest_id in task.spec.eligible_destinations:
            dst = self.stations[dest_id]
            if dest_id == exclude or not dst.online:
                continue
            cap = dst.spec.storage_capacity
            if cap is not None:
                held = set(self.ledger.items_owned_by(station_owner(dest_id)))
                if len(held | (dst.reserved_storage - {task.spec.item_id})) >= cap:
                    continue
            if math.isinf(self._tt(from_node, dst.node)):
                continue
            options.append(dst)
        if not options:
            return None
        primary = task.spec.destination
        if self.policy.assignment != "station_aware":
            for dst in options:
                if dst.id == primary:
                    return primary
            return min(options, key=lambda d: (self._tt(from_node, d.node), d.id)).id

        def finish(dst: Station) -> Tuple[float, str]:
            travel = self._tt(from_node, dst.node)
            return (travel + max(0.0, dst.workload_s(self.now, robot.id) - travel)
                    + dst.spec.service_s, dst.id)

        return min(options, key=finish).id

    # ============================================================== planning
    def _set_target(self, robot: RobotRec, purpose: Optional[str],
                    target: Optional[str]) -> None:
        robot.purpose, robot.target = purpose, target
        robot.attempts = 0
        robot.replans = 0
        self._sync_station_claims(robot)

    def _sync_station_claims(self, robot: RobotRec) -> None:
        """Drop queue places and permits the robot no longer needs."""
        for station in self.stations.values():
            bound = robot.purpose == "TASK" and robot.target == station.node
            if bound:
                station.inbound.add(robot.id)
            else:
                station.inbound.discard(robot.id)
            present = robot.at_node == station.node or \
                self.traffic.holder_of(node_res(station.node)) == robot.id
            if not bound and not present and not station.robot_in_service(robot.id):
                station.leave(robot.id)

    def _congestion_cost(self, robot: RobotRec):
        penalty = self.policy.congestion_penalty_s
        holder = self.traffic.holder
        me = robot.id

        def extra(edge_id: str, to_node: str) -> float:
            cost = 0.0
            if holder.get(edge_res(edge_id), me) != me:
                cost += penalty
            if holder.get(node_res(to_node), me) != me:
                cost += penalty
            return cost
        return extra

    def _search(self, robot: RobotRec, start: str, target: str,
                skip_edge: Optional[str] = None) -> Optional[Tuple[float, Route]]:
        blocked = set(self.traffic.blocked)
        if skip_edge:
            blocked.add(skip_edge)
        extra = self._congestion_cost(robot) \
            if self.policy.routing == "congestion_aware" else None
        return self.planner.route(start, target, blocked, extra)

    def _find_route(self, robot: RobotRec) -> Optional[Route]:
        target = robot.target
        if robot.at_node is not None:
            found = self._search(robot, robot.at_node, target)
            return None if found is None else found[1]
        # mid-edge: leave by whichever end gives the better total
        edge = self.scenario.edges[robot.on_edge]
        odom = robot.odom
        ends = [robot.heading_to] + [n for n in (edge.a, edge.b) if n != robot.heading_to]
        if self.traffic.blocked.get(edge.id) == "OBSTACLE_SUSPECTED":
            ends = ends[1:]  # the way ahead is presumed obstructed
        best = None
        for end in ends:
            node = self.scenario.nodes[end]
            lead = (math.hypot(odom.x - node.x, odom.y - node.y) if odom
                    else edge.length_m) / self.planner.speed
            if end == target:
                cand = (lead, [(edge.id, end)])
            else:
                found = self._search(robot, end, target, skip_edge=edge.id)
                if found is None:
                    continue
                cand = (lead + found[0], [(edge.id, end)] + found[1])
            if best is None or cand[0] < best[0] - 1e-9:
                best = cand
        return None if best is None else best[1]

    def _plan(self, robot: RobotRec, reason: Optional[str]) -> bool:
        previous = [e for e, _ in robot.route]
        route = self._find_route(robot)
        if route is None:
            self._enter_noroute(robot)
            return False
        robot.route = route
        robot.route_rev += 1
        robot.mode = PLAN
        self._clear_wait(robot)
        if reason:
            task = self.tasks.get(robot.task_id) if robot.task_id else None
            nxt = [e for e, _ in route]
            self.emit("ROUTE_REPLANNED", robot_id=robot.id, task_id=robot.task_id,
                      item_id=task.spec.item_id if task else None,
                      goal_gen=robot.goal_gen + 1, route_rev=robot.route_rev,
                      reason=reason, previous=previous, next=nxt)
            if nxt != previous and reason != "ROUTE_RESTORED":
                self.emit("DETOUR_STARTED", robot_id=robot.id, task_id=robot.task_id,
                          route_rev=robot.route_rev, next=nxt)
        return True

    def _enter_noroute(self, robot: RobotRec) -> None:
        task = self.tasks.get(robot.task_id) if robot.task_id else None
        self._clear_wait(robot)
        if task and task.state in fsm.TRAVEL:
            task.checkpoint = task.state
            self._set_state(task, fsm.RECOVERING, reason="NO_ROUTE")
        robot.route = []
        if robot.mode != NOROUTE:
            robot.noroute_since = self.now
            self.emit("ROUTE_UNAVAILABLE", robot_id=robot.id, task_id=robot.task_id,
                      target=robot.target, closure_rev=self.traffic.closure_rev)
        robot.mode = NOROUTE
        robot.noroute_rev = self.traffic.closure_rev

    # =============================================================== traffic
    def _set_wait(self, robot: RobotRec, resources: List[str], reason: str,
                  station: Optional[str] = None) -> None:
        if robot.wait_since is None:
            robot.wait_since = self.now
            self.emit("GRANT_WAIT_STARTED", robot_id=robot.id, task_id=robot.task_id,
                      resources=resources, reason=reason)
        robot.wait_res, robot.wait_reason, robot.wait_station = resources, reason, station

    def _clear_wait(self, robot: RobotRec) -> None:
        if robot.wait_since is not None:
            self.emit("GRANT_WAIT_ENDED", robot_id=robot.id, task_id=robot.task_id,
                      waited_s=round((self.now - robot.wait_since) / 1e9, 3),
                      reason=robot.wait_reason)
        robot.wait_since = None
        robot.wait_res, robot.wait_reason, robot.wait_station = [], None, None

    def _traffic_step(self) -> None:
        movers = [r for r in self.robots.values() if r.mode == PLAN]
        movers.sort(key=lambda r: (r.wait_since if r.wait_since is not None
                                   else self.now, r.id))
        for robot in movers:
            self._try_step(robot)

    def _try_step(self, robot: RobotRec) -> None:
        if robot.mode != PLAN or robot.stop or robot.odom_stale:
            return
        if robot.needs_rest:
            o = robot.odom
            if o is None or abs(o.v) >= self.policy.stop_lin_tol_mps \
                    or abs(o.w) >= self.policy.stop_ang_tol_rps:
                return
            robot.needs_rest = False
            self._reconcile_occupancy(robot)
        if not robot.route:
            if robot.at_node is not None and robot.at_node == robot.target:
                self._arrived(robot)
            elif robot.target is not None:
                self._plan(robot, "ROUTE_EMPTY")
            else:
                robot.mode = HOLD if robot.hold else IDLE
            return
        for index, (edge_id, _) in enumerate(robot.route):
            exiting = index == 0 and robot.on_edge == edge_id
            if self.traffic.is_blocked(edge_id) and not exiting:
                if self._plan(robot, "CURRENT_ROUTE_EDGE_BLOCKED"):
                    break
                return
        edge_id, to_node = robot.route[0]
        station = self.station_by_node.get(robot.target) \
            if robot.purpose == "TASK" else None
        if station and to_node in station.zone and robot.id not in station.permits:
            if station.enqueue(robot.id):
                self.emit("STATION_ENQUEUED", station_id=station.id,
                          robot_id=robot.id, task_id=robot.task_id,
                          position=len(station.queue))
            if not station.try_permit(robot.id):
                if not station.online and self._divert(robot, "STATION_OFFLINE"):
                    return
                self._set_wait(robot, ["station:" + station.id], "STATION_QUEUE",
                               station.id)
                return
            self.emit("STATION_PERMIT_GRANTED", station_id=station.id,
                      robot_id=robot.id, task_id=robot.task_id)
        need = [edge_res(edge_id), node_res(to_node)]
        if self.traffic.acquire(robot.id, need):
            self._clear_wait(robot)
            self._start_goal(robot, edge_id, to_node)
            return
        self._set_wait(robot, self.traffic.conflicts(robot.id, need), "TRAFFIC")
        self._maybe_switch_route(robot)

    def _route_cost(self, robot: RobotRec, route: Route) -> float:
        extra = self._congestion_cost(robot)
        return sum(self.planner.edge_cost(e) + extra(e, n) for e, n in route)

    def _maybe_switch_route(self, robot: RobotRec) -> None:
        """Congestion-aware re-route with hysteresis so routes do not flip-flop."""
        p = self.policy
        if p.routing != "congestion_aware" or robot.at_node is None \
                or robot.wait_since is None or robot.replans >= p.max_replans_per_leg:
            return
        if self.now - robot.wait_since < s_to_ns(p.replan_wait_s):
            return
        found = self._search(robot, robot.at_node, robot.target)
        if found is None or found[1] == robot.route:
            return
        if found[0] < self._route_cost(robot, robot.route) - p.replan_margin_s:
            robot.replans += 1
            self._plan(robot, "CONGESTION")

    def _start_goal(self, robot: RobotRec, edge_id: str, to_node: str) -> None:
        robot.goal_gen += 1
        goal_id = "%s-g%d" % (robot.id, robot.goal_gen)
        robot.goal = Goal(goal_id, robot.goal_gen, edge_id, to_node, robot.at_node,
                          entered=robot.at_node is None)
        robot.last_goal_id = goal_id
        robot.on_edge, robot.at_node = edge_id, None
        robot.heading_to = to_node
        robot.mode = NAV
        robot.progress_ns = self.now
        robot.progress_pose = None
        self.emit("NAV_GOAL_STARTED", robot_id=robot.id, task_id=robot.task_id,
                  goal_id=goal_id, goal_gen=robot.goal_gen, edge_id=edge_id,
                  to_node=to_node, route_rev=robot.route_rev, purpose=robot.purpose)
        self.emit("EDGE_ENTERED", robot_id=robot.id, edge_id=edge_id, goal_gen=robot.goal_gen)
        self.backend.send_goal(robot.id, goal_id, robot.goal_gen, edge_id, to_node)

    def _fence(self, robot: RobotRec, reason: str) -> None:
        """Old goal can no longer advance business state; ask it to cancel."""
        goal = robot.goal
        if goal is None:
            return
        robot.fenced.add(goal.goal_id)
        robot.goal = None
        robot.needs_rest = True
        if robot.mode == NAV:
            robot.mode = PLAN
        self.emit("NAV_GOAL_FENCED", robot_id=robot.id, task_id=robot.task_id,
                  goal_id=goal.goal_id, goal_gen=goal.generation, reason=reason)
        self.backend.cancel_goal(robot.id, goal.goal_id)

    def _release_node(self, robot: RobotRec, node_id: str) -> None:
        if self.traffic.release(robot.id, node_res(node_id)):
            self.emit("NODE_CLEARED", robot_id=robot.id, node_id=node_id)
            self._sync_station_claims(robot)

    def _arrived(self, robot: RobotRec) -> None:
        purpose = robot.purpose
        if purpose in ("PARK", "RETREAT"):
            task = self.tasks.get(robot.task_id) if robot.task_id else None
            if task is not None:
                self._set_target(robot, "TASK", self._task_station(task).node)
                self._plan(robot, "RETREAT_COMPLETE")
            else:
                robot.purpose = robot.target = None
                robot.mode = HOLD if robot.hold else IDLE
            return
        task = self.tasks[robot.task_id]
        station = self._task_station(task)
        pickup = task.state == fsm.TO_PICKUP
        self.emit("STATION_ARRIVAL", robot_id=robot.id, task_id=task.id,
                  station_id=station.id, item_id=task.spec.item_id)
        self._set_state(task, fsm.PICKUP_QUEUE if pickup else fsm.DROPOFF_QUEUE,
                        station_id=station.id)
        robot.mode = STATION
        robot.deny_reason = None
        if station.enqueue(robot.id):
            self.emit("STATION_ENQUEUED", station_id=station.id, robot_id=robot.id,
                      task_id=task.id, position=len(station.queue))

    # ============================================================== stations
    def _admission_denial(self, robot: RobotRec, task: TaskRec, station: Station,
                          phase: str) -> Optional[str]:
        if not station.online:
            return "STATION_OFFLINE"
        if robot.stop:
            return "STOP_ACTIVE"
        if robot.odom is None or robot.odom_stale:
            return "STALE_POSE"
        if not station.try_permit(robot.id):
            return "STATION_QUEUE"
        if station.free_slot() is None:
            return "SLOT_BUSY"
        if not robot.settle.settled():
            return "NOT_SETTLED"
        item = task.spec.item_id
        if phase == "pickup":
            if self.ledger.owner_of(item) != station_owner(station.id):
                return "ITEM_NOT_AT_SOURCE"
            if len(robot.carrying) >= robot.capacity:
                return "ROBOT_FULL"
        else:
            if self.ledger.owner_of(item) != robot_owner(robot.id):
                return "ROBOT_NOT_CARRYING_ITEM"
            cap = station.spec.storage_capacity
            if cap is not None and \
                    len(self.ledger.items_owned_by(station_owner(station.id))) >= cap:
                return "DESTINATION_FULL"
        return None

    def _station_admissions(self) -> None:
        for robot_id in sorted(self.robots):
            robot = self.robots[robot_id]
            if robot.mode != STATION:
                continue
            task = self.tasks[robot.task_id]
            if task.state == fsm.PICKUP_QUEUE:
                phase = "pickup"
            elif task.state == fsm.DROPOFF_QUEUE:
                phase = "drop"
            else:
                continue
            station = self._task_station(task)
            reason = self._admission_denial(robot, task, station, phase)
            if reason:
                if reason in ("STATION_OFFLINE", "DESTINATION_FULL") and phase == "drop" \
                        and self._divert(robot, reason):
                    continue
                if robot.deny_reason != reason:
                    robot.deny_reason = reason
                    self.emit("STATION_ADMISSION_DENIED", station_id=station.id,
                              robot_id=robot.id, task_id=task.id, reason=reason)
                continue
            robot.deny_reason = None
            slot = station.free_slot()
            task.transfer_gen[phase] += 1
            gen = task.transfer_gen[phase]
            due = self.now + s_to_ns(station.spec.service_s)
            token = Token("%s-%s-%d" % (task.id, phase, gen),
                          transfer_key(self.run_id, task.id, phase, gen), task.id,
                          robot.id, station.id, task.spec.item_id, phase, gen, slot,
                          self.now, due)
            station.begin(token)
            task.token = token
            self.emit("PICKUP_STARTED" if phase == "pickup" else "DROPOFF_STARTED",
                      task_id=task.id, robot_id=robot.id, item_id=token.item_id,
                      station_id=station.id, transfer_id=token.transfer_id, slot=slot)
            self._set_state(task, fsm.PICKING if phase == "pickup" else fsm.DROPPING,
                            station_id=station.id)
            self._timer(due, "SERVICE_DONE", token)
            self._timer(due + s_to_ns(self.policy.ack_timeout_s), "ACK_TIMEOUT", token)

    def _divert(self, robot: RobotRec, reason: str) -> bool:
        task = self.tasks.get(robot.task_id) if robot.task_id else None
        if task is None or task.state not in (fsm.TO_DROPOFF, fsm.DROPOFF_QUEUE):
            return False
        here = robot.at_node or robot.heading_to
        new = self._choose_destination(task, robot, here, exclude=task.dest)
        if new is None:
            return False
        old = task.dest
        self.stations[old].reserved_storage.discard(task.spec.item_id)
        task.dest = new
        self.stations[new].reserved_storage.add(task.spec.item_id)
        self.emit("DESTINATION_DIVERTED", task_id=task.id, robot_id=robot.id,
                  previous=old, station_id=new, reason=reason)
        if task.state == fsm.DROPOFF_QUEUE:
            self._set_state(task, fsm.TO_DROPOFF, reason=reason)
        self._clear_wait(robot)
        self._set_target(robot, "TASK", self.stations[new].node)
        self._plan(robot, "DESTINATION_DIVERTED")
        return True

    def _completion(self, token: Token) -> TransferCompletion:
        return TransferCompletion(token.key, token.transfer_id, token.task_id,
                                  token.robot_id, token.station_id, token.item_id,
                                  token.phase, token.generation, token.slot)

    def _service_done(self, token: Token) -> None:
        station = self.stations[token.station_id]
        station.finish(token)  # the equipment now records the transfer as done
        if station.ack_lost_armed > 0:
            station.ack_lost_armed -= 1
            self.emit("FAULT_EFFECT", kind="ack_lost", station_id=station.id,
                      transfer_id=token.transfer_id)
            return
        self.submit(self._completion(token))
        if station.ack_duplicate_armed > 0:
            station.ack_duplicate_armed -= 1
            self.emit("FAULT_EFFECT", kind="ack_duplicate", station_id=station.id,
                      transfer_id=token.transfer_id)
            self.submit(self._completion(token))

    def _ack_timeout(self, token: Token) -> None:
        task = self.tasks.get(token.task_id)
        if self.ledger.lookup(token.key) or task is None or task.token != token:
            return
        robot = self.robots[token.robot_id]
        if robot.held_transfer is not None:
            return  # outcome known, waiting for stop reconciliation
        done = self.stations[token.station_id].query(token.key)
        if done is None:
            self._timer(self.now + s_to_ns(self.policy.ack_timeout_s),
                        "ACK_TIMEOUT", token)
            return
        # The reply was lost. Ask by the same key and apply the stored outcome.
        self.emit("ACK_TIMEOUT_RECONCILED", task_id=token.task_id,
                  station_id=token.station_id, transfer_id=token.transfer_id,
                  key=token.key)
        self._on_transfer(self._completion(done))

    def _transfer_parties(self, m: TransferCompletion) -> Tuple[str, str]:
        st, rb = station_owner(m.station_id), robot_owner(m.robot_id)
        return (st, rb) if m.phase == "pickup" else (rb, st)

    def _validate_transfer(self, m: TransferCompletion,
                           task: Optional[TaskRec]) -> Optional[str]:
        if task is None:
            return "UNKNOWN_TASK"
        token = task.token
        if token is None:
            return "NO_ACTIVE_TRANSFER"
        expected_state = fsm.PICKING if token.phase == "pickup" else fsm.DROPPING
        if m.phase != token.phase or task.state != expected_state:
            return "WRONG_PHASE"
        if m.generation != token.generation:
            return "STALE_GENERATION"
        if m.station_id != token.station_id:
            return "WRONG_STATION"
        if m.item_id != token.item_id:
            return "WRONG_ITEM"
        if m.robot_id != token.robot_id:
            return "WRONG_ROBOT"
        if m.slot != token.slot:
            return "SLOT_MISMATCH"
        if m.transfer_id != token.transfer_id or m.key != token.key:
            return "TOKEN_MISMATCH"
        source, _ = self._transfer_parties(m)
        if self.ledger.owner_of(m.item_id) != source:
            return "CUSTODY_MISMATCH"
        return None

    def _on_transfer(self, m: TransferCompletion) -> None:
        source, target = self._transfer_parties(m)
        attempted = dict(task_id=m.task_id, robot_id=m.robot_id,
                         station_id=m.station_id, item_id=m.item_id,
                         transfer_id=m.transfer_id, phase=m.phase,
                         generation=m.generation, slot=m.slot)
        if self.ledger.lookup(m.key) is not None:
            result = self.ledger.commit(m.key, m.transfer_id, m.item_id, source,
                                        target, self.now)
            if result.status == "DUPLICATE":
                self.emit("DUPLICATE_TRANSFER_ACK", stored_commit_ns=result.record.commit_ns,
                          custody=self.ledger.owner_of(m.item_id), **attempted)
            else:
                self.emit("TRANSFER_CONFLICT", reason=result.reason, **attempted)
            return
        task = self.tasks.get(m.task_id)
        reason = self._validate_transfer(m, task)
        if reason:
            token = task.token if task else None
            self.emit("STATION_UPDATE_REJECTED", reason=reason,
                      expected_station=token.station_id if token else None,
                      expected_transfer=token.transfer_id if token else None,
                      custody=self.ledger.owner_of(m.item_id), **attempted)
            return
        robot = self.robots[m.robot_id]
        if robot.stop:
            # Outcome is known but no custody moves while the stop is latched.
            robot.held_transfer = m
            self.emit("TRANSFER_HELD_BY_STOP", **attempted)
            return
        token = task.token
        station = self.stations[m.station_id]
        result = self.ledger.commit(m.key, m.transfer_id, m.item_id, source, target,
                                    self.now)
        if result.status != "COMMITTED":
            self.emit("STATION_UPDATE_REJECTED", reason=result.reason or result.status,
                      **attempted)
            return
        station.release_slot(token)
        task.token = None
        common = dict(task_id=task.id, robot_id=robot.id, item_id=m.item_id,
                      station_id=station.id, transfer_id=m.transfer_id,
                      custody_after=target)
        if m.phase == "pickup":
            robot.carrying.append(m.item_id)
            self.ledger.unreserve(m.item_id, task.id)
            self.emit("PICKUP_COMMITTED", **common)
            self._set_state(task, fsm.CARRYING)
            dest = self._choose_destination(task, robot, station.node) \
                or task.spec.destination
            task.dest = dest
            self.stations[dest].reserved_storage.add(m.item_id)
            self.emit("DESTINATION_SELECTED", task_id=task.id, robot_id=robot.id,
                      station_id=dest, policy=self.policy.assignment)
            self._set_state(task, fsm.TO_DROPOFF)
            self._set_target(robot, "TASK", self.stations[dest].node)
            self._plan(robot, None)
        else:
            robot.carrying.remove(m.item_id)
            station.reserved_storage.discard(m.item_id)
            self.emit("DROPOFF_COMMITTED", **common)
            self._set_state(task, fsm.COMPLETED)
            self.completed.append(task.id)
            self.emit("TASK_COMPLETED", task_id=task.id, robot_id=robot.id,
                      item_id=m.item_id, station_id=station.id,
                      release_ns=task.release_ns,
                      cycle_s=round((self.now - task.release_ns) / 1e9, 6))
            robot.task_id = None
            robot.mode = IDLE
            self._set_target(robot, None, None)

    # ============================================================= telemetry
    def _on_odom(self, o: Odom) -> None:
        robot = self.robots.get(o.robot_id)
        if robot is None:
            return
        robot.odom = o
        if robot.odom_stale:
            robot.odom_stale = False
            robot.progress_ns = self.now
            self.emit("ODOM_FRESH", robot_id=robot.id)
        nodes = self.scenario.nodes
        if robot.on_edge:
            edge = self.scenario.edges[robot.on_edge]
            goal = robot.goal
            if goal and not goal.entered and goal.start_node:
                start = nodes[goal.start_node]
                if math.hypot(o.x - start.x, o.y - start.y) > 0.05:
                    goal.entered = True
            # Release an end node only once the whole footprint is clear of it.
            for end in (edge.a, edge.b):
                if end == robot.heading_to:
                    continue
                if self.traffic.holder_of(node_res(end)) == robot.id:
                    n = nodes[end]
                    if math.hypot(o.x - n.x, o.y - n.y) > self.footprint + 0.05:
                        self._release_node(robot, end)
        pose = robot.progress_pose
        if pose is None or math.hypot(o.x - pose[0], o.y - pose[1]) > \
                self.policy.stall_distance_m or \
                abs(math.atan2(math.sin(o.yaw - pose[2]), math.cos(o.yaw - pose[2]))) > \
                self.policy.stall_yaw_rad:
            robot.progress_pose = (o.x, o.y, o.yaw)
            robot.progress_ns = self.now
        target = None
        if robot.at_node:
            n = nodes[robot.at_node]
            target = (n.x, n.y)
        robot.settle.update(o, target)
        if robot.stop_monitor:
            report = robot.stop_monitor.update(o)
            if report:
                name = report.pop("event")
                self.emit(name, robot_id=robot.id, stop_epoch=self.stop_epoch, **report)

    def _reconcile_occupancy(self, robot: RobotRec) -> None:
        """Use physical evidence even when a result cannot advance the task."""
        o = robot.odom
        if o is None or robot.on_edge is None or robot.goal is not None:
            return
        if abs(o.v) >= self.policy.stop_lin_tol_mps:
            return
        edge = self.scenario.edges[robot.on_edge]
        for end in (edge.a, edge.b):
            n = self.scenario.nodes[end]
            if math.hypot(o.x - n.x, o.y - n.y) <= 0.01 and \
                    self.traffic.holder_of(node_res(end)) in (None, robot.id):
                self.traffic.acquire(robot.id, [node_res(end)])
                self.traffic.release(robot.id, edge_res(edge.id))
                other = edge.b if end == edge.a else edge.a
                robot.on_edge, robot.at_node = None, end
                self._release_node(robot, other)
                if robot.route and robot.route[0] == (edge.id, end):
                    robot.route.pop(0)
                self.emit("OCCUPANCY_RECONCILED", robot_id=robot.id, node_id=end,
                          edge_id=edge.id)
                return

    def _on_nav_result(self, m: NavResult) -> None:
        robot = self.robots.get(m.robot_id)
        if robot is None:
            self.emit("INPUT_REJECTED", reason="UNKNOWN_ROBOT", robot_id=m.robot_id)
            return
        if m.run_epoch != self.run_epoch:
            self.emit("EPOCH_REJECTED", robot_id=m.robot_id, goal_id=m.goal_id,
                      message_epoch=m.run_epoch, run_epoch=self.run_epoch)
            return
        goal = robot.goal
        if goal is None or m.goal_id != goal.goal_id or m.generation != goal.generation:
            # A late result may describe real movement, so keep the physical
            # picture honest, but it cannot advance the active business task.
            self.emit("STALE_RESULT_IGNORED", robot_id=robot.id, task_id=robot.task_id,
                      goal_id=m.goal_id, goal_gen=m.generation, status=m.status,
                      active_goal=goal.goal_id if goal else None,
                      fenced=m.goal_id in robot.fenced)
            self._reconcile_occupancy(robot)
            return
        robot.goal = None
        edge = self.scenario.edges[goal.edge_id]
        if m.status == SUCCEEDED:
            node = self.scenario.nodes[goal.to_node]
            o = robot.odom
            if o is not None and not robot.odom_stale and \
                    math.hypot(o.x - node.x, o.y - node.y) > 0.25:
                self.emit("NAV_RESULT_REJECTED", robot_id=robot.id, goal_id=m.goal_id,
                          reason="POSE_MISMATCH")
                robot.mode = PLAN
                self._recover(robot, "POSE_MISMATCH")
                return
            robot.on_edge, robot.at_node = None, goal.to_node
            self.traffic.release(robot.id, edge_res(edge.id))
            other = edge.b if goal.to_node == edge.a else edge.a
            self._release_node(robot, other)
            self.emit("EDGE_EXITED", robot_id=robot.id, task_id=robot.task_id,
                      edge_id=edge.id, node_id=goal.to_node, goal_id=m.goal_id,
                      goal_gen=m.generation)
            if robot.route and robot.route[0] == (edge.id, goal.to_node):
                robot.route.pop(0)
            robot.mode = PLAN
            robot.attempts = 0
            return
        robot.mode = PLAN
        robot.needs_rest = True
        self.emit("NAV_GOAL_FAILED", robot_id=robot.id, task_id=robot.task_id,
                  goal_id=m.goal_id, goal_gen=m.generation, status=m.status,
                  reason=m.reason)
        if m.status == REJECTED:
            # Never entered: the grant is an unused promise and can be returned.
            if goal.start_node is not None:
                robot.on_edge, robot.at_node = None, goal.start_node
                self.traffic.release(robot.id, edge_res(edge.id))
                self._release_node(robot, goal.to_node)
            self._recover(robot, "NAV_REJECTED")
        else:
            # braking may have carried the robot onto a node
            self._reconcile_occupancy(robot)
            self._recover(robot, "NAV_ABORTED" if m.status == ABORTED else "NAV_CANCELED")

    # ============================================================== recovery
    def _recover(self, robot: RobotRec, reason: str) -> None:
        task = self.tasks.get(robot.task_id) if robot.task_id else None
        robot.attempts += 1
        delay_s = self.policy.retry_delay_s(robot.attempts)
        exhausted = robot.attempts > self.policy.max_retries
        why = "RETRY_EXHAUSTED:" + reason
        if task and not exhausted and self.now + s_to_ns(delay_s) > task.deadline_ns:
            exhausted, why = True, "DEADLINE_EXCEEDED:" + reason
        if exhausted:
            if task:
                self._end_task(task, fsm.FAILED, why)
            else:
                robot.purpose = robot.target = None
                robot.route = []
                robot.mode = HOLD
                self.emit("ROBOT_HOLD", robot_id=robot.id, reason=why)
            return
        self._clear_wait(robot)
        if task and task.state in fsm.TRAVEL:
            task.checkpoint = task.state
            self._set_state(task, fsm.RECOVERING, reason=reason)
        robot.mode = RECOVERY
        robot.recovery_seq += 1
        self.emit("RECOVERY_STARTED", robot_id=robot.id, task_id=robot.task_id,
                  reason=reason, attempt=robot.attempts, delay_s=delay_s,
                  checkpoint=task.checkpoint if task else None,
                  custody=[robot_owner(robot.id)] if robot.carrying else None)
        self._timer(self.now + s_to_ns(delay_s), "RETRY", (robot.id, robot.recovery_seq))

    def _retry(self, robot_id: str, seq: int) -> None:
        robot = self.robots[robot_id]
        if robot.mode != RECOVERY or robot.recovery_seq != seq:
            return
        if robot.stop or robot.odom_stale:
            self._timer(self.now + s_to_ns(0.5), "RETRY", (robot_id, seq))
            return
        task = self.tasks.get(robot.task_id) if robot.task_id else None
        self.emit("RETRY_STARTED", robot_id=robot.id, task_id=robot.task_id,
                  attempt=robot.attempts, goal_gen=robot.goal_gen + 1)
        if task and task.state == fsm.RECOVERING:
            self._set_state(task, task.checkpoint)
        robot.mode = PLAN
        if robot.target is None:
            robot.mode = HOLD if robot.hold else IDLE
        else:
            self._plan(robot, "RETRY")

    def _watchdogs(self) -> None:
        p = self.policy
        stale_ns = s_to_ns(p.odom_stale_s)
        stall_ns = s_to_ns(p.stall_window_s)
        for robot_id in sorted(self.robots):
            robot = self.robots[robot_id]
            fresh = robot.odom is not None and self.now - robot.odom.stamp_ns <= stale_ns
            if not fresh and not robot.odom_stale and robot.odom is not None:
                robot.odom_stale = True
                self.emit("ODOM_STALE", robot_id=robot.id,
                          age_s=round((self.now - robot.odom.stamp_ns) / 1e9, 3))
            if robot.mode == NAV and robot.goal and not robot.stop and fresh \
                    and self.now - robot.progress_ns > stall_ns:
                goal = robot.goal
                self.emit("NAV_STALL_DETECTED", robot_id=robot.id, task_id=robot.task_id,
                          goal_id=goal.goal_id, edge_id=goal.edge_id)
                inside = goal.entered and self._inside_edge(robot)
                self._fence(robot, "STALL")
                if inside and self.traffic.block(goal.edge_id, "OBSTACLE_SUSPECTED"):
                    self.emit("EDGE_BLOCKED", edge_id=goal.edge_id,
                              reason="OBSTACLE_SUSPECTED",
                              closure_rev=self.traffic.closure_rev)
                    self._timer(self.now + s_to_ns(p.obstacle_reprobe_s), "REPROBE",
                                goal.edge_id)
                self._recover(robot, "NAV_STALL")
            elif robot.mode == NOROUTE:
                if self.traffic.closure_rev != robot.noroute_rev:
                    robot.noroute_rev = self.traffic.closure_rev
                    route = self._find_route(robot)
                    if route is not None:
                        task = self.tasks.get(robot.task_id) if robot.task_id else None
                        if task and task.state == fsm.RECOVERING:
                            self._set_state(task, task.checkpoint)
                        robot.mode = PLAN
                        self._plan(robot, "ROUTE_RESTORED")
                        continue
                if self.now - robot.noroute_since > s_to_ns(p.no_route_timeout_s):
                    task = self.tasks.get(robot.task_id) if robot.task_id else None
                    if task:
                        self._end_task(task, fsm.FAILED, "NO_ROUTE_TIMEOUT")
                    else:
                        robot.purpose = robot.target = None
                        robot.mode = HOLD if robot.hold else IDLE

    def _inside_edge(self, robot: RobotRec) -> bool:
        o = robot.odom
        edge = self.scenario.edges[robot.on_edge]
        return all(math.hypot(o.x - self.scenario.nodes[n].x,
                              o.y - self.scenario.nodes[n].y) > self.footprint
                   for n in (edge.a, edge.b))

    def _on_edge_block(self, m: EdgeBlock) -> None:
        if not self.traffic.block(m.edge_id, m.reason):
            return
        self.emit("EDGE_BLOCKED", edge_id=m.edge_id, reason=m.reason,
                  closure_rev=self.traffic.closure_rev)
        for robot_id in sorted(self.robots):
            robot = self.robots[robot_id]
            goal = robot.goal
            if goal and goal.edge_id == m.edge_id and goal.start_node \
                    and not goal.entered:
                # Granted but not yet crossed: revoke before entry.
                # Occupancy is given back only once telemetry shows the robot
                # came to rest on its start node (see _try_step).
                self._fence(robot, "GRANT_REVOKED")
                robot.heading_to = goal.start_node
                self.emit("GRANT_REVOKED", robot_id=robot.id, task_id=robot.task_id,
                          edge_id=m.edge_id, goal_id=goal.goal_id)

    # ================================================================== stop
    def _scope(self, scope: str) -> List[RobotRec]:
        if scope == "all":
            return [self.robots[r] for r in sorted(self.robots)]
        return [self.robots[scope]] if scope in self.robots else []

    def _on_stop_assert(self, m: StopAssert) -> None:
        p = self.policy
        self.stop_epoch += 1
        affected = []
        for robot in self._scope(m.scope):
            if robot.stop == "LATCHED":
                continue
            fresh_latch = robot.stop is None
            robot.stop = "LATCHED"
            # The command gate acts on its own; it does not wait for this queue.
            self.backend.set_stop(robot.id, True)
            if robot.goal:
                self._fence(robot, "STOP")
            self._clear_wait(robot)
            if fresh_latch:
                robot.stop_monitor = StopMonitor(
                    self.now, robot.odom, p.stop_lin_tol_mps, p.stop_ang_tol_rps,
                    s_to_ns(p.settle_dwell_s), s_to_ns(p.stop_bound_s))
            affected.append(robot.id)
        self.emit("STOP_ASSERTED", scope=m.scope, stop_epoch=self.stop_epoch,
                  reason=m.reason, robots=affected)

    def _on_stop_clear(self, m: StopClear) -> None:
        cleared = []
        for robot in self._scope(m.scope):
            if robot.stop == "LATCHED":
                robot.stop = "CLEARED"  # cause gone; motion stays inhibited
                cleared.append(robot.id)
        self.emit("STOP_CLEARED", scope=m.scope, stop_epoch=self.stop_epoch,
                  robots=cleared)

    def _on_stop_resume(self, m: StopResume) -> None:
        p = self.policy
        for robot in self._scope(m.scope):
            if robot.stop is None:
                continue
            o = robot.odom
            reason = None
            if robot.stop == "LATCHED":
                reason = "STOP_REASON_ACTIVE"
            elif o is None or robot.odom_stale:
                reason = "STALE_OBSERVATION"
            elif abs(o.v) >= p.stop_lin_tol_mps or abs(o.w) >= p.stop_ang_tol_rps:
                reason = "ROBOT_MOVING"
            if reason:
                self.emit("STOP_RESUME_REJECTED", robot_id=robot.id, reason=reason,
                          stop_epoch=self.stop_epoch)
                continue
            robot.stop = None
            robot.stop_monitor = None
            robot.progress_ns = self.now
            self.backend.set_stop(robot.id, False)
            self.emit("STOP_RESUMED", robot_id=robot.id, stop_epoch=self.stop_epoch,
                      next_goal_gen=robot.goal_gen + 1)
            if robot.held_transfer is not None:
                held, robot.held_transfer = robot.held_transfer, None
                self.emit("TRANSFER_RECONCILED_AFTER_STOP", robot_id=robot.id,
                          transfer_id=held.transfer_id, key=held.key)
                self._on_transfer(held)

    def stop_state(self) -> Dict[str, Any]:
        return {"stop_epoch": self.stop_epoch, "stamp_ns": self.now,
                "robots": {r.id: (r.stop or "CLEAR") for r in self.robots.values()}}

    # ============================================================== deadlock
    def _wait_for(self) -> Dict[str, Set[str]]:
        graph: Dict[str, Set[str]] = {}
        for robot in self.robots.values():
            if robot.mode != PLAN or robot.wait_since is None or robot.stop:
                continue
            holders: Set[str] = set()
            if robot.wait_station:
                holders |= set(self.stations[robot.wait_station].permits)
            else:
                for res in robot.wait_res:
                    holder = self.traffic.holder_of(res)
                    if holder:
                        holders.add(holder)
            holders.discard(robot.id)
            if holders:
                graph[robot.id] = holders
        return graph

    def _deadlocks(self) -> None:
        graph = self._wait_for()
        cycles = {tuple(c) for c in find_cycles(graph)} if len(graph) > 1 else set()
        for key in [k for k in self._cycles if k not in cycles]:
            info = self._cycles.pop(key)
            if info["detected"]:
                self.emit("DEADLOCK_RESOLVED", robots=list(key),
                          duration_s=round((self.now - info["since"]) / 1e9, 3))
        persist = s_to_ns(self.policy.deadlock_persist_s)
        for key in sorted(cycles):
            info = self._cycles.setdefault(
                key, {"since": self.now, "detected": False, "next_try": 0,
                      "unresolved_logged": False})
            if self.now - info["since"] < persist:
                continue  # debounce short-lived observations
            if not info["detected"]:
                info["detected"] = True
                self.emit("DEADLOCK_DETECTED", robots=list(key),
                          wait_for={r: sorted(graph[r]) for r in key},
                          resources={r: self.robots[r].wait_res for r in key})
            if self.now < info["next_try"]:
                continue
            info["next_try"] = self.now + persist
            if not self._resolve(key) and not info["unresolved_logged"]:
                info["unresolved_logged"] = True
                self.emit("DEADLOCK_UNRESOLVED", robots=list(key),
                          reason="NO_SAFE_RETREAT", intervention_required=True)

    def _resolve(self, members: Tuple[str, ...]) -> bool:
        """Send one participant to a reachable empty bay off the others' paths."""
        wanted: Set[str] = set()
        for rid in members:
            wanted |= {n for _, n in self.robots[rid].route}
        docks = set(self.station_by_node)
        candidates = sorted((self.robots[r] for r in members),
                            key=lambda r: (bool(r.carrying), r.id))
        options = []
        for rank, robot in enumerate(candidates):
            if robot.at_node is None:
                continue
            for edge_id, node_id in self.scenario.neighbors(robot.at_node):
                if self.traffic.is_blocked(edge_id) or node_id in docks:
                    continue
                if self.traffic.conflicts(robot.id, [edge_res(edge_id), node_res(node_id)]):
                    continue
                others = wanted - {n for _, n in robot.route}
                options.append(((node_id in others,
                                 not self.scenario.nodes[node_id].parking, rank,
                                 edge_id), robot, edge_id, node_id))
        if not options:
            return False
        _, robot, edge_id, node_id = min(options, key=lambda o: o[0])
        self.traffic.acquire(robot.id, [edge_res(edge_id), node_res(node_id)])
        self._clear_wait(robot)
        robot.purpose, robot.target = "RETREAT", node_id
        robot.route = [(edge_id, node_id)]
        robot.route_rev += 1
        self._sync_station_claims(robot)
        self.emit("DEADLOCK_RECOVERY_STARTED", robots=list(members),
                  yielding_robot=robot.id, bay=node_id, edge_id=edge_id)
        self._start_goal(robot, edge_id, node_id)
        return True

    # ================================================================ yields
    def _yields(self) -> None:
        """An idle robot sitting on something a working robot needs moves off."""
        for robot_id in sorted(self.robots):
            waiter = self.robots[robot_id]
            if waiter.wait_since is None:
                continue
            holders: Set[str] = set()
            if waiter.wait_station:
                holders |= set(self.stations[waiter.wait_station].permits)
            for res in waiter.wait_res:
                holder = self.traffic.holder_of(res)
                if holder:
                    holders.add(holder)
            for holder_id in sorted(holders - {waiter.id}):
                holder = self.robots[holder_id]
                if holder.mode in (IDLE, HOLD) and holder.at_node and not holder.stop \
                        and holder.purpose is None and not holder.odom_stale:
                    self._send_park(holder)

    def _send_park(self, robot: RobotRec) -> bool:
        zones: Set[str] = set()
        for station in self.stations.values():
            zones |= station.zone
        options = []
        for node in self.scenario.nodes.values():
            if node.id == robot.at_node or self.traffic.holder_of(node_res(node.id)):
                continue
            if node.id in self.station_by_node:
                continue
            cost = self._tt(robot.at_node, node.id)
            if not math.isinf(cost):
                # parking bays first, open floor next, dock approaches last
                rank = 0 if node.parking else (2 if node.id in zones else 1)
                options.append((rank, cost, node.id))
        if not options:
            return False
        options.sort()
        for _, _, node_id in options[:3]:
            robot.purpose, robot.target = "PARK", node_id
            robot.attempts = robot.replans = 0
            if self._plan(robot, None):
                self.emit("ROBOT_YIELDING", robot_id=robot.id, to_node=node_id)
                self._sync_station_claims(robot)
                return True
        robot.purpose = robot.target = None
        robot.mode = HOLD if robot.hold else IDLE
        return False

    # ============================================================ inspection
    def query_station(self, station_id: str) -> Dict[str, Any]:
        """Bounded read-only snapshot for diagnostics."""
        snap = self.stations[station_id].snapshot()
        snap["items"] = self.ledger.items_owned_by(station_owner(station_id))[:50]
        snap["stamp_ns"] = self.now
        return snap

    def craft_invalid_update(self, variant: str,
                             station_id: Optional[str] = None) -> Optional[TransferCompletion]:
        """Build a contradictory station acknowledgment for fault injection."""
        token = None
        for station in sorted(self.stations.values(), key=lambda s: s.id):
            if station_id and station.id != station_id:
                continue
            for slot in sorted(station.active):
                token = station.active[slot]
                break
            if token:
                break
        if token is None:
            return None
        m = self._completion(token)
        fields = dict(m.__dict__)
        if variant == "wrong_station":
            fields["station_id"] = next(s for s in sorted(self.stations)
                                        if s != token.station_id)
        elif variant == "wrong_item":
            fields["item_id"] = token.item_id + "-x"
        elif variant == "wrong_task":
            fields["task_id"] = token.task_id + "-x"
        elif variant == "stale_generation":
            fields["generation"] = token.generation - 1
        elif variant == "wrong_phase":
            fields["phase"] = "drop" if token.phase == "pickup" else "pickup"
        elif variant == "wrong_slot":
            fields["slot"] = token.slot + 1
        return TransferCompletion(**fields)

    def check_invariants(self) -> None:
        """Durable properties that must hold after every accepted transition."""
        def fail(msg: str) -> None:
            raise InvariantViolation("t=%.3fs %s" % (self.now / 1e9, msg))

        for station in self.stations.values():
            if len(station.active) > station.spec.slots:
                fail("station %s over slot capacity" % station.id)
            if len(station.permits) > station.spec.slots:
                fail("station %s over permit capacity" % station.id)
            cap = station.spec.storage_capacity
            if cap is not None and \
                    len(self.ledger.items_owned_by(station_owner(station.id))) > cap:
                fail("station %s over storage capacity" % station.id)
        owners = set(self.ledger.owner.values())
        valid = {station_owner(s) for s in self.stations} | \
            {robot_owner(r) for r in self.robots}
        if not owners <= valid:
            fail("item with unknown owner %s" % sorted(owners - valid))
        for robot in self.robots.values():
            owned = self.ledger.items_owned_by(robot_owner(robot.id))
            if sorted(robot.carrying) != owned:
                fail("robot %s carrying %s but ledger says %s"
                     % (robot.id, robot.carrying, owned))
            if len(owned) > robot.capacity:
                fail("robot %s over tote capacity" % robot.id)
            if robot.at_node and \
                    self.traffic.holder_of(node_res(robot.at_node)) != robot.id:
                fail("robot %s at %s without holding it" % (robot.id, robot.at_node))
            if robot.on_edge and \
                    self.traffic.holder_of(edge_res(robot.on_edge)) != robot.id:
                fail("robot %s on %s without holding it" % (robot.id, robot.on_edge))
            if robot.task_id:
                task = self.tasks[robot.task_id]
                if task.robot != robot.id or task.state in fsm.TERMINAL:
                    fail("robot %s bound to task %s inconsistently" % (robot.id, task.id))
        active = [t.robot for t in self.tasks.values()
                  if t.robot and t.state not in fsm.TERMINAL]
        if len(active) != len(set(active)):
            fail("a robot holds two active assignments")
        if len(self.completed) != len(set(self.completed)):
            fail("task completed twice")
