"""Deterministic release and fault schedule.

Equal-time items are ordered by a stable priority and then by id: a stop or
closure is injected before a clear, and both come before a task release or
movement admission scheduled for the same instant.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Dict, List

from .model import Scenario, s_to_ns

PRIO_INJECT = 0
PRIO_CLEAR = 1
PRIO_RESUME = 2
PRIO_RELEASE = 3

# fault kinds that have a matching clear action after duration_s
_TIMED = ("edge_block", "edge_obstacle", "station_offline", "stop")


@dataclass(order=True)
class ScheduleItem:
    at_ns: int
    priority: int
    ident: str
    action: str = field(compare=False)
    payload: Dict[str, Any] = field(compare=False, default_factory=dict)


def build_schedule(scenario: Scenario, offset_ns: int = 0) -> List[ScheduleItem]:
    items: List[ScheduleItem] = []
    for task in scenario.tasks:
        items.append(ScheduleItem(offset_ns + s_to_ns(task.release_s), PRIO_RELEASE,
                                  "task:" + task.id, "release",
                                  {"task_id": task.id}))
    for index, fault in enumerate(scenario.faults):
        ident = "fault:%04d:%s" % (index, fault.kind)
        payload = dict(fault.params)
        payload["fault_id"] = "f%04d" % index
        at = offset_ns + s_to_ns(fault.at_s)
        items.append(ScheduleItem(at, PRIO_INJECT, ident, fault.kind, payload))
        if fault.kind in _TIMED:
            end = at + s_to_ns(fault.get("duration_s"))
            items.append(ScheduleItem(end, PRIO_CLEAR, ident, fault.kind + ":clear",
                                      payload))
            if fault.kind == "stop" and fault.get("auto_resume", True):
                items.append(ScheduleItem(end, PRIO_RESUME, ident, "stop:resume",
                                          payload))
    items.sort()
    return items
