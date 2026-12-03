"""Immutable inputs to the orchestrator and the robot-backend contract.

ROS callbacks (or the headless engine) place these on the orchestrator's
queue; the orchestrator applies one at a time.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import List, Optional, Tuple

SUCCEEDED = "SUCCEEDED"
ABORTED = "ABORTED"
CANCELED = "CANCELED"
REJECTED = "REJECTED"


@dataclass(frozen=True)
class Odom:
    robot_id: str
    stamp_ns: int
    x: float
    y: float
    yaw: float
    v: float
    w: float


@dataclass(frozen=True)
class NavResult:
    robot_id: str
    goal_id: str
    generation: int
    status: str
    run_epoch: int
    reason: Optional[str] = None


@dataclass(frozen=True)
class TaskRelease:
    task_id: str


@dataclass(frozen=True)
class TaskCancel:
    task_id: str


@dataclass(frozen=True)
class EdgeBlock:
    edge_id: str
    reason: str = "SCHEDULED_CLOSURE"


@dataclass(frozen=True)
class EdgeUnblock:
    edge_id: str


@dataclass(frozen=True)
class StationAvailability:
    station_id: str
    online: bool


@dataclass(frozen=True)
class StopAssert:
    scope: str = "all"
    reason: str = "TEST_STOP"


@dataclass(frozen=True)
class StopClear:
    scope: str = "all"


@dataclass(frozen=True)
class StopResume:
    scope: str = "all"


@dataclass(frozen=True)
class TransferCompletion:
    """Station acknowledgment that a transfer finished."""
    key: str
    transfer_id: str
    task_id: str
    robot_id: str
    station_id: str
    item_id: str
    phase: str
    generation: int
    slot: int


class RobotBackend:
    """What the orchestrator needs from robot execution.

    Implemented by the headless kinematic backend and by the ROS 2 adapter
    bridge. Goal outcomes come back asynchronously as NavResult.
    """

    run_epoch: int = 1

    def send_goal(self, robot_id: str, goal_id: str, generation: int,
                  edge_id: str, to_node: str) -> None:
        raise NotImplementedError

    def cancel_goal(self, robot_id: str, goal_id: str) -> None:
        raise NotImplementedError

    def set_stop(self, robot_id: str, latched: bool) -> None:
        raise NotImplementedError

    def effective_command(self, robot_id: str) -> Tuple[float, float]:
        """(requested, effective) linear command after stop arbitration."""
        raise NotImplementedError

    def ready(self) -> Tuple[bool, Optional[str]]:
        raise NotImplementedError

    def step(self) -> List[object]:
        raise NotImplementedError
