"""Headless kinematic robot backend with a fixed simulation timestep.

It stands in for Gazebo plus the C++ robot adapter: robots rotate in place,
then follow a trapezoidal speed profile along a graph edge, and report
odometry and goal results. The command gate is modelled here: while a stop is
latched the effective drive command is zero regardless of what the goal
controller requests.

This is a kinematic model, not physics. It has no slip, contact or sensor
noise; it exists so that workflow, traffic and recovery logic can be tested
deterministically and quickly.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

from warehouse_scenarios.model import Scenario, s_to_ns

from .messages import (ABORTED, CANCELED, REJECTED, SUCCEEDED, NavResult, Odom,
                       RobotBackend)

HEADING_TOL = 0.02
MIN_CREEP = 0.05


def wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass
class _Goal:
    goal_id: str
    generation: int
    edge_id: str
    to_node: str
    ending: Optional[str] = None       # CANCELED / ABORTED once decelerating
    cancel_at_ns: Optional[int] = None  # cancel request takes effect here
    reason: Optional[str] = None


class _Robot:
    def __init__(self, robot_id: str, node: str, x: float, y: float):
        self.id = robot_id
        self.node: Optional[str] = node
        self.edge: Optional[str] = None
        self.s = 0.0                    # distance from edge.a while on an edge
        self.x, self.y, self.yaw = x, y, 0.0
        self.v = 0.0
        self.w = 0.0
        self.direction = 1.0            # sign of travel along the edge
        self.goal: Optional[_Goal] = None
        self.stop_latched = False
        self.stop_effective_ns = 0
        self.stall_until_ns = -1
        self.odom_drop_until_ns = -1
        self.reject_next = 0
        self.cmd_requested = 0.0
        self.cmd_effective = 0.0


class KinematicBackend(RobotBackend):
    def __init__(self, scenario: Scenario, dt_s: float = 0.1, run_epoch: int = 1):
        self.scenario = scenario
        self.model = scenario.robot_model
        self.dt_ns = s_to_ns(dt_s)
        self.dt = dt_s
        self.now_ns = 0
        self.run_epoch = run_epoch
        self.clock_frozen = False
        self.obstacles: Dict[str, Tuple[str, float]] = {}  # id -> (edge, s)
        self.robots: Dict[str, _Robot] = {}
        self._pending: List[object] = []
        for spec in scenario.robots:
            node = scenario.nodes[spec.start_node]
            self.robots[spec.id] = _Robot(spec.id, node.id, node.x, node.y)

    # ------------------------------------------------------------ contract
    def ready(self) -> Tuple[bool, Optional[str]]:
        seen = {}
        for robot in self.robots.values():
            if robot.node in seen:
                return False, "START_POSE_IN_USE:%s" % robot.node
            seen[robot.node] = robot.id
        return True, None

    def send_goal(self, robot_id, goal_id, generation, edge_id, to_node) -> None:
        robot = self.robots[robot_id]
        reason = self._goal_problem(robot, edge_id, to_node)
        if robot.reject_next > 0:
            robot.reject_next -= 1
            reason = "INJECTED_REJECT"
        if reason:
            self._pending.append(NavResult(robot_id, goal_id, generation, REJECTED,
                                           self.run_epoch, reason))
            return
        if robot.edge is None and robot.node == to_node:
            # already at the requested node: nothing to drive
            self._pending.append(NavResult(robot_id, goal_id, generation, SUCCEEDED,
                                           self.run_epoch, "ALREADY_AT_TARGET"))
            return
        if robot.goal is not None:  # preempt
            old = robot.goal
            self._pending.append(NavResult(robot_id, old.goal_id, old.generation,
                                           CANCELED, self.run_epoch, "PREEMPTED"))
        edge = self.scenario.edges[edge_id]
        if robot.edge is None:
            robot.edge = edge_id
            robot.s = 0.0 if robot.node == edge.a else edge.length_m
            robot.node = None
        robot.goal = _Goal(goal_id, generation, edge_id, to_node)

    def cancel_goal(self, robot_id, goal_id) -> None:
        robot = self.robots[robot_id]
        goal = robot.goal
        if goal and goal.goal_id == goal_id and not goal.ending \
                and goal.cancel_at_ns is None:
            # a cancel reaches the controller after the same reaction delay
            goal.cancel_at_ns = self.now_ns + s_to_ns(self.model.reaction_delay_s)

    def set_stop(self, robot_id, latched) -> None:
        robot = self.robots[robot_id]
        if latched and not robot.stop_latched:
            robot.stop_effective_ns = self.now_ns + s_to_ns(self.model.reaction_delay_s)
        robot.stop_latched = latched

    def effective_command(self, robot_id) -> Tuple[float, float]:
        robot = self.robots[robot_id]
        return robot.cmd_requested, robot.cmd_effective

    # --------------------------------------------------------- fault hooks
    def inject_abort(self, robot_id: str) -> bool:
        robot = self.robots[robot_id]
        if robot.goal and not robot.goal.ending:
            robot.goal.ending = ABORTED
            robot.goal.reason = "INJECTED_ABORT"
            return True
        return False

    def inject_reject(self, robot_id: str, count: int = 1) -> None:
        self.robots[robot_id].reject_next += count

    def inject_stall(self, robot_id: str, duration_s: float) -> None:
        self.robots[robot_id].stall_until_ns = self.now_ns + s_to_ns(duration_s)

    def inject_odom_dropout(self, robot_id: str, duration_s: float) -> None:
        self.robots[robot_id].odom_drop_until_ns = self.now_ns + s_to_ns(duration_s)

    def place_obstacle(self, obstacle_id: str, edge_id: str, fraction: float) -> None:
        self.obstacles[obstacle_id] = (edge_id,
                                       fraction * self.scenario.edges[edge_id].length_m)

    def remove_obstacle(self, obstacle_id: str) -> None:
        self.obstacles.pop(obstacle_id, None)

    def freeze_clock(self) -> None:
        self.clock_frozen = True

    # ---------------------------------------------------------------- step
    def step(self) -> List[object]:
        out, self._pending = self._pending, []
        if self.clock_frozen:
            return out
        self.now_ns += self.dt_ns
        for robot_id in sorted(self.robots):
            robot = self.robots[robot_id]
            result = self._advance(robot)
            if self.now_ns >= robot.odom_drop_until_ns:
                out.append(Odom(robot.id, self.now_ns, robot.x, robot.y, robot.yaw,
                                robot.v, robot.w))
            if result is not None:
                out.append(result)
        return out

    # ------------------------------------------------------------ internals
    def _goal_problem(self, robot: _Robot, edge_id: str, to_node: str) -> Optional[str]:
        edge = self.scenario.edges.get(edge_id)
        if edge is None or to_node not in (edge.a, edge.b):
            return "BAD_GOAL"
        if robot.edge is not None:
            return None if robot.edge == edge_id else "BAD_GOAL"
        other = edge.b if to_node == edge.a else edge.a
        if robot.node == to_node:
            return None
        if robot.node != other:
            return "BAD_GOAL"
        if edge.directed and to_node != edge.b:
            return "ILLEGAL_DIRECTION"
        return None

    def _brake(self, robot: _Robot) -> None:
        robot.w = 0.0
        if robot.v > 0.0:
            robot.v = max(0.0, robot.v - self.model.decel_mps2 * self.dt)
            self._move(robot, robot.v * self.dt)

    def _move(self, robot: _Robot, distance: float) -> None:
        if robot.edge is None or distance <= 0.0:
            return
        edge = self.scenario.edges[robot.edge]
        robot.s = min(edge.length_m, max(0.0, robot.s + robot.direction * distance))
        a, b = self.scenario.nodes[edge.a], self.scenario.nodes[edge.b]
        f = robot.s / edge.length_m
        robot.x, robot.y = a.x + (b.x - a.x) * f, a.y + (b.y - a.y) * f

    def _limit(self, robot: _Robot, target_s: float) -> float:
        """Distance the robot may still travel before the target or an obstacle."""
        remaining = abs(target_s - robot.s)
        clearance = self.model.footprint_radius_m + 0.15
        for edge_id, pos in self.obstacles.values():
            if edge_id != robot.edge:
                continue
            ahead = (pos - robot.s) * robot.direction
            if ahead >= 0.0:
                remaining = min(remaining, max(0.0, ahead - clearance))
        return remaining

    def _advance(self, robot: _Robot) -> Optional[NavResult]:
        goal = robot.goal
        gated = robot.stop_latched and self.now_ns >= robot.stop_effective_ns
        robot.cmd_requested = 0.0
        robot.cmd_effective = 0.0
        if goal is None:
            self._brake(robot)
            return None
        if goal.cancel_at_ns is not None and not goal.ending \
                and self.now_ns >= goal.cancel_at_ns:
            goal.ending, goal.reason = CANCELED, "CANCEL_REQUESTED"
        if goal.ending:
            self._brake(robot)
            if robot.v == 0.0:
                robot.goal = None
                self._settle_if_at_node(robot)
                return NavResult(robot.id, goal.goal_id, goal.generation, goal.ending,
                                 self.run_epoch, goal.reason)
            return None

        edge = self.scenario.edges[goal.edge_id]
        target_s = edge.length_m if goal.to_node == edge.b else 0.0
        a, b = self.scenario.nodes[edge.a], self.scenario.nodes[edge.b]
        heading = math.atan2(b.y - a.y, b.x - a.x)
        want_dir = 1.0 if goal.to_node == edge.b else -1.0
        if want_dir < 0:
            heading = wrap(heading + math.pi)
        error = wrap(heading - robot.yaw)
        robot.cmd_requested = self.model.max_speed_mps

        if gated:  # command gate: stop wins over the goal controller
            self._brake(robot)
            return None
        if abs(error) > HEADING_TOL:
            if robot.v > 0.0:  # finish moving before turning
                self._brake(robot)
                return None
            if self.now_ns < robot.stall_until_ns:
                robot.w = 0.0
                return None
            limit = self.model.max_yaw_rate_rps
            robot.w = max(-limit, min(limit, error / self.dt))
            robot.yaw = wrap(robot.yaw + robot.w * self.dt)
            robot.cmd_effective = 0.0
            return None

        robot.w = 0.0
        robot.direction = want_dir
        remaining = self._limit(robot, target_s)
        to_target = abs(target_s - robot.s)
        if self.now_ns < robot.stall_until_ns:
            robot.v = 0.0
            return None
        if remaining <= 1e-9 and to_target > 1e-6:
            robot.v = 0.0  # held by an obstacle
            return None
        v_brake = math.sqrt(2.0 * self.model.decel_mps2 * remaining)
        v_des = min(self.model.max_speed_mps, max(v_brake, MIN_CREEP))
        if robot.v < v_des:
            robot.v = min(v_des, robot.v + self.model.accel_mps2 * self.dt)
        else:
            robot.v = max(v_des, robot.v - self.model.decel_mps2 * self.dt)
        robot.cmd_effective = robot.v
        step = robot.v * self.dt
        if step >= to_target - 1e-9:
            self._move(robot, to_target)
            robot.s = target_s
            robot.v = 0.0
            robot.goal = None
            self._settle_if_at_node(robot)
            return NavResult(robot.id, goal.goal_id, goal.generation, SUCCEEDED,
                             self.run_epoch)
        self._move(robot, min(step, remaining))
        return None

    def _settle_if_at_node(self, robot: _Robot) -> None:
        if robot.edge is None:
            return
        edge = self.scenario.edges[robot.edge]
        if robot.s <= 1e-6:
            robot.node, robot.edge = edge.a, None
        elif robot.s >= edge.length_m - 1e-6:
            robot.node, robot.edge = edge.b, None
        if robot.edge is None:
            node = self.scenario.nodes[robot.node]
            robot.x, robot.y = node.x, node.y
