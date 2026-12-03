"""Station model: approach permits (FIFO queue), service slots, equipment record.

Three things are kept apart: the active service slots, the waiting queue for
the dock zone, and storage capacity. Availability (online/offline) is
separate from occupancy.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, List, Optional, Set

from warehouse_scenarios.model import Scenario, StationSpec


@dataclass(frozen=True)
class Token:
    """Authorisation for exactly one transfer."""
    transfer_id: str
    key: str
    task_id: str
    robot_id: str
    station_id: str
    item_id: str
    phase: str        # "pickup" | "drop"
    generation: int
    slot: int
    issued_ns: int
    due_ns: int


class Station:
    def __init__(self, spec: StationSpec, scenario: Scenario):
        self.spec = spec
        self.id = spec.id
        self.node = spec.node
        self.online = True
        # A dead-end dock shares its single access node with the exit path, so
        # a robot bound for the dock must hold a permit before entering either.
        touching = scenario.physical_neighbors(spec.node)
        self.zone: Set[str] = {spec.node}
        if len(touching) == 1:
            self.zone.add(touching[0][1])
        self.queue: List[str] = []            # robots waiting for a permit, FIFO
        self.permits: List[str] = []          # robots admitted to the zone
        self.active: Dict[int, Token] = {}    # slot -> token in service
        self.completed: Dict[str, Token] = {}  # equipment-side record by key
        self.inbound: Set[str] = set()        # robots whose current target is here
        self.reserved_storage: Set[str] = set()  # items promised a place here
        self.ack_lost_armed = 0
        self.ack_duplicate_armed = 0

    # queue and permits ---------------------------------------------------
    def enqueue(self, robot_id: str) -> bool:
        if robot_id in self.queue or robot_id in self.permits:
            return False
        self.queue.append(robot_id)
        return True

    def try_permit(self, robot_id: str) -> bool:
        """Strict FIFO: only the queue head may take a free permit."""
        if robot_id in self.permits:
            return True
        if not self.online or len(self.permits) >= self.spec.slots:
            return False
        if not self.queue or self.queue[0] != robot_id:
            return False
        self.queue.pop(0)
        self.permits.append(robot_id)
        return True

    def leave(self, robot_id: str) -> None:
        if robot_id in self.queue:
            self.queue.remove(robot_id)
        if robot_id in self.permits:
            self.permits.remove(robot_id)
        self.inbound.discard(robot_id)

    # service slots -------------------------------------------------------
    def free_slot(self) -> Optional[int]:
        for slot in range(self.spec.slots):
            if slot not in self.active:
                return slot
        return None

    def robot_in_service(self, robot_id: str) -> bool:
        return any(t.robot_id == robot_id for t in self.active.values())

    def begin(self, token: Token) -> None:
        if token.slot in self.active:
            raise RuntimeError("slot %d of %s already in service" % (token.slot, self.id))
        self.active[token.slot] = token

    def finish(self, token: Token) -> None:
        """Equipment completes the physical transfer and remembers it."""
        self.completed[token.key] = token

    def release_slot(self, token: Token) -> None:
        if self.active.get(token.slot) == token:
            del self.active[token.slot]

    def query(self, key: str) -> Optional[Token]:
        return self.completed.get(key)

    def workload_s(self, now_ns: int, exclude: Optional[str] = None) -> float:
        """Service time already committed ahead of a new arrival."""
        total = 0.0
        busy = set()
        for token in self.active.values():
            total += max(0.0, (token.due_ns - now_ns) / 1e9)
            busy.add(token.robot_id)
        waiting = (set(self.queue) | set(self.permits) | self.inbound) - busy
        waiting.discard(exclude)
        return total + len(waiting) * self.spec.service_s

    def snapshot(self) -> Dict[str, object]:
        return {"station_id": self.id, "online": self.online,
                "slots": self.spec.slots, "queue": list(self.queue),
                "permits": list(self.permits),
                "active": [t.transfer_id for t in self.active.values()]}
