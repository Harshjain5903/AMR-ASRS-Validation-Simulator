"""Tolerance-and-dwell monitors over fresh odometry.

A zero command is distinct from measured zero velocity after deceleration,
so both monitors judge measured motion, sampled, with an explicit dwell.
"""
from __future__ import annotations

import math
from typing import Any, Dict, Optional

from .messages import Odom


class SettleCheck:
    """Pose and speed must hold continuously for a dwell before a transfer."""

    def __init__(self, pos_tol_m: float, lin_tol: float, ang_tol: float,
                 dwell_ns: int):
        self.pos_tol_m = pos_tol_m
        self.lin_tol = lin_tol
        self.ang_tol = ang_tol
        self.dwell_ns = dwell_ns
        self.since_ns: Optional[int] = None
        self.target: Optional[tuple] = None
        self.last_ns: Optional[int] = None

    def update(self, odom: Odom, target_xy: Optional[tuple]) -> None:
        if target_xy != self.target:
            self.target, self.since_ns = target_xy, None
        self.last_ns = odom.stamp_ns
        good = (target_xy is not None
                and math.hypot(odom.x - target_xy[0], odom.y - target_xy[1]) <= self.pos_tol_m
                and abs(odom.v) < self.lin_tol and abs(odom.w) < self.ang_tol)
        if not good:
            self.since_ns = None
        elif self.since_ns is None:
            self.since_ns = odom.stamp_ns

    def settled(self) -> bool:
        return (self.since_ns is not None and self.last_ns is not None
                and self.last_ns - self.since_ns >= self.dwell_ns)


class StopMonitor:
    """Confirms measured motion ceases after a stop assertion.

    Reports stopping time and distance, a violation if sustained low speed
    does not begin within the bound, and any motion while still latched.
    """

    def __init__(self, asserted_ns: int, odom: Optional[Odom], lin_tol: float,
                 ang_tol: float, dwell_ns: int, bound_ns: int):
        self.asserted_ns = asserted_ns
        self.start_xy = (odom.x, odom.y) if odom else None
        self.start_speed = abs(odom.v) if odom else None
        self.lin_tol, self.ang_tol = lin_tol, ang_tol
        self.dwell_ns, self.bound_ns = dwell_ns, bound_ns
        self.quiet_since: Optional[int] = None
        self.confirmed = False
        self.violated = False
        self.moved_after = False

    def update(self, odom: Odom) -> Optional[Dict[str, Any]]:
        quiet = abs(odom.v) < self.lin_tol and abs(odom.w) < self.ang_tol
        if self.confirmed:
            if not quiet and not self.moved_after:
                self.moved_after = True
                return {"event": "STOP_VIOLATION", "reason": "MOTION_WHILE_LATCHED",
                        "speed_mps": round(abs(odom.v), 4)}
            return None
        if not quiet:
            self.quiet_since = None
        elif self.quiet_since is None:
            self.quiet_since = odom.stamp_ns
        if self.quiet_since is not None and \
                odom.stamp_ns - self.quiet_since >= self.dwell_ns:
            self.confirmed = True
            began = self.quiet_since - self.asserted_ns
            distance = None
            if self.start_xy is not None:
                distance = round(math.hypot(odom.x - self.start_xy[0],
                                            odom.y - self.start_xy[1]), 4)
            return {"event": "STOP_MOTION_CONFIRMED",
                    "stop_time_s": round(max(0, began) / 1e9, 4),
                    "stop_distance_m": distance,
                    "initial_speed_mps": self.start_speed,
                    "within_bound": began <= self.bound_ns}
        if not self.violated and self.quiet_since is None and \
                odom.stamp_ns - self.asserted_ns > self.bound_ns:
            self.violated = True
            return {"event": "STOP_VIOLATION", "reason": "NOT_STOPPED_WITHIN_BOUND",
                    "speed_mps": round(abs(odom.v), 4)}
        return None
