"""Policy configuration: the business rules a benchmark compares.

`baseline` is FIFO task selection, nearest idle robot, shortest open route,
the task's primary destination and a fixed retry delay. The other presets
switch on one mechanism at a time so a gain is never attributed to a single
change after several were combined.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, replace
from typing import Any, Dict


@dataclass(frozen=True)
class Policy:
    name: str = "baseline"
    # assignment: "nearest" (FIFO task, nearest idle robot) or "station_aware"
    # (rank task/robot pairs by predicted finish time, choose among eligible
    # destinations by predicted wait)
    assignment: str = "nearest"
    # routing: "shortest" or "congestion_aware"
    routing: str = "shortest"
    # retry: "fixed" or "backoff" (capped exponential)
    retry: str = "fixed"

    retry_base_s: float = 2.0
    retry_cap_s: float = 8.0
    max_retries: int = 2

    aging: bool = True
    aging_interval_s: float = 60.0      # one priority level per interval waited
    aging_credit_per_s: float = 0.2     # station_aware: seconds of score per second waited
    aging_credit_cap_s: float = 120.0
    max_wait_flag_s: float = 300.0

    congestion_penalty_s: float = 6.0
    replan_wait_s: float = 1.5          # congestion_aware: wait before considering a switch
    replan_margin_s: float = 2.0        # required improvement (hysteresis)
    max_replans_per_leg: int = 3

    task_deadline_s: float = 900.0
    no_route_timeout_s: float = 60.0
    stall_window_s: float = 3.0
    stall_distance_m: float = 0.05
    stall_yaw_rad: float = 0.05
    obstacle_reprobe_s: float = 15.0
    odom_stale_s: float = 0.5
    ack_timeout_s: float = 2.0
    deadlock_persist_s: float = 2.0

    dock_pos_tol_m: float = 0.10
    stop_lin_tol_mps: float = 0.02
    stop_ang_tol_rps: float = 0.05
    settle_dwell_s: float = 0.20
    stop_bound_s: float = 2.50

    def retry_delay_s(self, attempt: int) -> float:
        """Delay before retry number `attempt` (1-based)."""
        if self.retry == "backoff":
            return min(self.retry_cap_s, self.retry_base_s / 2.0 * (2 ** (attempt - 1)))
        return self.retry_base_s

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


PRESETS: Dict[str, Policy] = {
    "baseline": Policy(),
    "route_only": Policy(name="route_only", routing="congestion_aware"),
    "station_only": Policy(name="station_only", assignment="station_aware"),
    "retry_only": Policy(name="retry_only", retry="backoff"),
    "variant": Policy(name="variant", assignment="station_aware",
                      routing="congestion_aware", retry="backoff"),
}


def get_policy(name: str, **overrides: Any) -> Policy:
    if name not in PRESETS:
        raise ValueError("unknown policy %r (known: %s)" % (name, ", ".join(sorted(PRESETS))))
    return replace(PRESETS[name], **overrides) if overrides else PRESETS[name]
