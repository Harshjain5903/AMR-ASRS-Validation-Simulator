"""ROS 2 orchestrator node.

Runs the same engine and orchestrator as the headless runner, with the ROS
backend in place of the kinematic one. Everything executes on one
single-threaded executor, so callbacks only queue observations and the
sim-time timer applies them: there is exactly one transition authority.

Parameters
    scenario        path to the scenario JSON (required)
    policy          policy preset name (default "baseline")
    out_dir         where events and the manifest are written (default "runs")
    run_epoch       distinguishes this launch from earlier ones (default 1)
    tick_hz         orchestrator tick rate in simulated time (default 10.0)
    ready_timeout_s wall seconds to wait for clock, servers, odometry (30.0)
    stall_timeout_s wall seconds without a simulated tick before the run is
                    declared invalid (15.0)

NOTE: written against ROS 2 Jazzy (rclpy); not executed where this repository
was authored (no ROS installation there).
"""
from __future__ import annotations

import json
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from warehouse_interfaces.msg import TaskEvent
from warehouse_interfaces.srv import QueryStation, StopCommand

from warehouse_scenarios import ScenarioError, load_scenario

from .engine import HeadlessEngine
from .messages import StopAssert, StopClear, StopResume
from .policy import get_policy
from .ros_backend import RosBackend

_EVENT_FIELDS = ("task_id", "robot_id", "item_id", "station_id", "goal_id",
                 "transfer_id", "reason")


def _to_time(ns: int):
    from builtin_interfaces.msg import Time
    return Time(sec=int(ns // 1_000_000_000), nanosec=int(ns % 1_000_000_000))


class OrchestratorNode(Node):
    def __init__(self):
        super().__init__("warehouse_orchestrator")
        scenario_path = self.declare_parameter("scenario", "").value
        policy = self.declare_parameter("policy", "baseline").value
        out_dir = self.declare_parameter("out_dir", "runs").value
        run_epoch = int(self.declare_parameter("run_epoch", 1).value)
        tick_hz = float(self.declare_parameter("tick_hz", 10.0).value)
        self._ready_timeout = float(self.declare_parameter("ready_timeout_s", 30.0).value)
        self._stall_timeout = float(self.declare_parameter("stall_timeout_s", 15.0).value)
        if not scenario_path:
            raise RuntimeError("parameter 'scenario' is required")
        try:
            scenario = load_scenario(scenario_path)
        except ScenarioError as exc:
            # Refuse to start rather than run a scenario that failed validation.
            raise RuntimeError("scenario rejected: %s"
                               % "; ".join(str(i) for i in exc.issues))

        self.backend = RosBackend(self, scenario, run_epoch)
        self.engine = HeadlessEngine(scenario, get_policy(policy), out_dir=out_dir,
                                     dt_s=1.0 / tick_hz, backend=self.backend,
                                     keep_events=False, run_epoch=run_epoch,
                                     wall_watchdog_s=self._stall_timeout)
        self.run_epoch = run_epoch

        # Events are a durable audit stream: reliable, bounded history.
        self._event_pub = self.create_publisher(
            TaskEvent, "/warehouse/task_events",
            QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE))
        self.engine.log.listeners.append(self._publish_event)
        self.create_service(QueryStation, "/warehouse/query_station", self._query_station)
        self.create_service(StopCommand, "/warehouse/stop_command", self._stop_command)

        self._wall_start = time.monotonic()
        self._last_tick_wall = self._wall_start
        self._done_reported = False
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        # Readiness and the stall watchdog must work while simulated time is
        # frozen, so they run on a steady clock. The tick runs on node time.
        self._supervisor = self.create_timer(0.2, self._supervise, clock=steady)
        self._tick = self.create_timer(1.0 / tick_hz, self._on_tick)

    # --------------------------------------------------------------- timers
    def _supervise(self) -> None:
        wall = time.monotonic()
        engine = self.engine
        if engine.finished:
            self._report_done()
            return
        if not engine.started:
            ok, reason = self.backend.ready()
            if ok:
                engine.start()
                self._last_tick_wall = wall
                self.get_logger().info("run %s ready at sim %.3f s"
                                       % (engine.run_id, engine.ready_ns / 1e9))
            elif wall - self._wall_start > self._ready_timeout:
                engine.start()   # records NOT_READY:<reason> as an invalid run
            return
        if wall - self._last_tick_wall > self._stall_timeout:
            engine._finish("CLOCK_STALLED", valid=False)

    def _on_tick(self) -> None:
        engine = self.engine
        if not engine.started or engine.finished:
            return
        self._last_tick_wall = time.monotonic()
        engine.step()
        if engine.finished:
            self._report_done()

    def _report_done(self) -> None:
        if self._done_reported:
            return
        self._done_reported = True
        engine = self.engine
        self.get_logger().info("run %s finished: %s (valid=%s) manifest=%s"
                               % (engine.run_id, engine.end_reason, engine.valid,
                                  engine.manifest_path))

    # ------------------------------------------------------------ interface
    def _publish_event(self, record: dict) -> None:
        msg = TaskEvent()
        msg.schema_version = record["schema_version"]
        msg.run_id = record["run_id"]
        msg.run_epoch = self.run_epoch
        msg.seq = record["seq"]
        msg.stamp = _to_time(record["sim_ns"])
        msg.event = record["event"]
        for name in _EVENT_FIELDS:
            value = record.get(name)
            if value is not None:
                setattr(msg, name, str(value))
        msg.payload_json = json.dumps(record, separators=(",", ":"))
        self._event_pub.publish(msg)

    def _query_station(self, request, response):
        orch = self.engine.orch
        response.found = request.station_id in orch.stations
        if response.found:
            snap = orch.query_station(request.station_id)
            response.online = bool(snap["online"])
            response.slots = int(snap["slots"])
            response.queue = [str(r) for r in snap["queue"]]
            response.permits = [str(r) for r in snap["permits"]]
            response.active_transfers = [str(t) for t in snap["active"]]
            response.items = [str(i) for i in snap["items"]]
            response.stamp = _to_time(snap["stamp_ns"])
        return response

    def _stop_command(self, request, response):
        orch = self.engine.orch
        scope = request.scope or "all"
        if scope != "all" and scope not in orch.robots:
            response.accepted = False
            response.message = "unknown scope %r" % scope
            return response
        if request.command == StopCommand.Request.ASSERT:
            orch.submit(StopAssert(scope, request.reason or "OPERATOR_STOP"))
        elif request.command == StopCommand.Request.CLEAR:
            orch.submit(StopClear(scope))
        elif request.command == StopCommand.Request.RESUME:
            orch.submit(StopResume(scope))
        else:
            response.accepted = False
            response.message = "unknown command %d" % request.command
            return response
        # Queued for the transition owner; the outcome appears as STOP_* events.
        response.accepted = True
        response.message = "queued"
        return response


def main(argv=None) -> None:
    rclpy.init(args=argv)
    node = OrchestratorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.engine.started and not node.engine.finished:
            node.engine._finish("STOPPED_BY_OPERATOR")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
