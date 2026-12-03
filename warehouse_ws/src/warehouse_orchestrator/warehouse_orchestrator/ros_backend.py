"""ROS 2 implementation of the robot-backend contract.

Bridges the orchestrator to one `robot_adapter_node` per robot:

    /<robot>/navigate_edge   action   goals, cancels and results
    /<robot>/odom            topic    observations (sensor QoS)
    /<robot>/cmd_vel         topic    observed only, for stop evidence
    /warehouse/stop_state    topic    latched stop state (reliable, transient local)

Callbacks never touch orchestrator state. They append immutable observations
to a list which `step()` hands to the engine, so the orchestrator remains the
single owner of every transition.

Frames: the diff-drive plugin reports odometry relative to each robot's spawn
pose. Robots spawn on their start node with zero yaw, so map = odom + start
node position. That offset is applied here and stands in for localization;
it is an idealisation, and drift is not modelled.

NOTE: written against ROS 2 Jazzy (rclpy). It has not been executed in the
environment where this repository was authored, which has no ROS installation.
"""
from __future__ import annotations

import math
from typing import Dict, List, Optional, Tuple

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from warehouse_interfaces.action import NavigateEdge
from warehouse_interfaces.msg import StopState

from warehouse_scenarios import Scenario

from .messages import (ABORTED, CANCELED, REJECTED, SUCCEEDED, NavResult, Odom,
                       RobotBackend)

_RESULT_STATUS = {NavigateEdge.Result.SUCCEEDED: SUCCEEDED,
                  NavigateEdge.Result.ABORTED: ABORTED,
                  NavigateEdge.Result.CANCELED: CANCELED,
                  NavigateEdge.Result.REJECTED: REJECTED}
_GOAL_STATUS = {GoalStatus.STATUS_SUCCEEDED: SUCCEEDED,
                GoalStatus.STATUS_ABORTED: ABORTED,
                GoalStatus.STATUS_CANCELED: CANCELED}


class _Link:
    """Per-robot connection state."""

    def __init__(self, origin: Tuple[float, float]):
        self.origin = origin
        self.client: Optional[ActionClient] = None
        self.latest_odom: Optional[Odom] = None
        self.odom_seen = False
        self.handles: Dict[str, object] = {}      # goal_id -> accepted goal handle
        self.cancel_pending: set = set()          # cancelled before acceptance
        self.cmd_effective = 0.0
        self.stop_epoch = 0


class RosBackend(RobotBackend):
    def __init__(self, node, scenario: Scenario, run_epoch: int = 1):
        self.node = node
        self.scenario = scenario
        self.run_epoch = run_epoch
        # Snapshot of simulated time, refreshed once per engine step so that
        # every decision inside one step sees the same clock value.
        self.now_ns = 0
        self._pending: List[object] = []
        self._stop_epoch = 0
        self.links: Dict[str, _Link] = {}
        stop_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._stop_pub = node.create_publisher(StopState, "/warehouse/stop_state", stop_qos)
        for spec in scenario.robots:
            start = scenario.nodes[spec.start_node]
            link = _Link((start.x, start.y))
            link.client = ActionClient(node, NavigateEdge, "/%s/navigate_edge" % spec.id)
            node.create_subscription(
                Odometry, "/%s/odom" % spec.id,
                lambda msg, rid=spec.id: self._on_odom(rid, msg), qos_profile_sensor_data)
            node.create_subscription(
                Twist, "/%s/cmd_vel" % spec.id,
                lambda msg, rid=spec.id: self._on_cmd(rid, msg), 1)
            self.links[spec.id] = link

    # ------------------------------------------------------------ contract
    def ready(self) -> Tuple[bool, Optional[str]]:
        if self.node.get_clock().now().nanoseconds == 0:
            return False, "NO_SIM_CLOCK"
        for rid in sorted(self.links):
            link = self.links[rid]
            if not link.client.server_is_ready():
                return False, "NO_ACTION_SERVER:%s" % rid
            if not link.odom_seen:
                return False, "NO_ODOMETRY:%s" % rid
        self.now_ns = self.node.get_clock().now().nanoseconds
        return True, None

    def send_goal(self, robot_id, goal_id, generation, edge_id, to_node) -> None:
        link = self.links[robot_id]
        target = self.scenario.nodes[to_node]
        goal = NavigateEdge.Goal()
        goal.goal_id = goal_id
        goal.generation = generation
        goal.run_epoch = self.run_epoch
        goal.edge_id = edge_id
        goal.to_node = to_node
        goal.x_m = target.x - link.origin[0]   # adapter works in the odom frame
        goal.y_m = target.y - link.origin[1]
        future = link.client.send_goal_async(goal)
        future.add_done_callback(
            lambda f, rid=robot_id, gid=goal_id, gen=generation:
            self._on_goal_response(rid, gid, gen, f))

    def cancel_goal(self, robot_id, goal_id) -> None:
        link = self.links[robot_id]
        handle = link.handles.get(goal_id)
        if handle is None:
            link.cancel_pending.add(goal_id)
        else:
            handle.cancel_goal_async()

    def set_stop(self, robot_id, latched) -> None:
        link = self.links[robot_id]
        if latched:
            self._stop_epoch += 1
            link.stop_epoch = self._stop_epoch
            self._publish_stop(robot_id, link.stop_epoch, StopState.LATCHED)
        else:
            # The orchestrator only calls this after an explicit resume, so
            # both steps of the adapter's clear-then-resume protocol follow.
            self._publish_stop(robot_id, link.stop_epoch, StopState.CLEARED_PENDING_RESUME)
            self._publish_stop(robot_id, link.stop_epoch, StopState.CLEAR)

    def effective_command(self, robot_id) -> Tuple[float, float]:
        # Only the gated output is observable on the topic; the adapter does
        # not publish the pre-gate request.
        effective = self.links[robot_id].cmd_effective
        return effective, effective

    def step(self) -> List[object]:
        self.now_ns = self.node.get_clock().now().nanoseconds
        out, self._pending = self._pending, []
        for rid in sorted(self.links):
            link = self.links[rid]
            if link.latest_odom is not None:
                out.append(link.latest_odom)
                link.latest_odom = None
        return out

    # ----------------------------------------------------------- callbacks
    def _publish_stop(self, robot_id: str, epoch: int, state: int,
                      reason: str = "") -> None:
        msg = StopState()
        msg.stamp = self.node.get_clock().now().to_msg()
        msg.run_epoch = self.run_epoch
        msg.stop_epoch = epoch
        msg.scope = robot_id
        msg.state = state
        msg.reason = reason
        self._stop_pub.publish(msg)

    def _on_odom(self, robot_id: str, msg: Odometry) -> None:
        link = self.links[robot_id]
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        link.latest_odom = Odom(robot_id, stamp,
                                msg.pose.pose.position.x + link.origin[0],
                                msg.pose.pose.position.y + link.origin[1],
                                yaw, msg.twist.twist.linear.x, msg.twist.twist.angular.z)
        link.odom_seen = True

    def _on_cmd(self, robot_id: str, msg: Twist) -> None:
        self.links[robot_id].cmd_effective = msg.linear.x

    def _on_goal_response(self, robot_id, goal_id, generation, future) -> None:
        link = self.links[robot_id]
        try:
            handle = future.result()
        except Exception as exc:  # noqa: BLE001 - transport failure is an outcome
            self._pending.append(NavResult(robot_id, goal_id, generation, REJECTED,
                                           self.run_epoch, "SEND_FAILED:%s" % exc))
            return
        if not handle.accepted:
            link.cancel_pending.discard(goal_id)
            self._pending.append(NavResult(robot_id, goal_id, generation, REJECTED,
                                           self.run_epoch, "GOAL_REJECTED"))
            return
        link.handles[goal_id] = handle
        if goal_id in link.cancel_pending:
            link.cancel_pending.discard(goal_id)
            handle.cancel_goal_async()
        handle.get_result_async().add_done_callback(
            lambda f, rid=robot_id, gid=goal_id, gen=generation:
            self._on_result(rid, gid, gen, f))

    def _on_result(self, robot_id, goal_id, generation, future) -> None:
        link = self.links[robot_id]
        link.handles.pop(goal_id, None)
        try:
            wrapped = future.result()
        except Exception as exc:  # noqa: BLE001
            self._pending.append(NavResult(robot_id, goal_id, generation, ABORTED,
                                           self.run_epoch, "RESULT_FAILED:%s" % exc))
            return
        result = wrapped.result
        # The action status is authoritative; the result fields carry the
        # identifiers the orchestrator uses to reject stale outcomes.
        status = _GOAL_STATUS.get(wrapped.status,
                                  _RESULT_STATUS.get(result.status, ABORTED))
        if result.goal_id:
            goal_id, generation, epoch = result.goal_id, result.generation, result.run_epoch
        else:  # server ended the goal without filling the result
            epoch = self.run_epoch
        self._pending.append(NavResult(robot_id, goal_id, generation, status, epoch,
                                       result.reason or None))
