"""Inventory custody and idempotent transfer ledger.

Every item has exactly one modeled owner. Reservation is not custody: a task
can reserve a tote at its source, but custody moves only on a committed
handoff. A transfer is identified by an idempotency key, so a repeated
delivery of the same completion returns the stored result instead of moving
the tote a second time.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, List, Optional


def station_owner(station_id: str) -> str:
    return "station:" + station_id


def robot_owner(robot_id: str) -> str:
    return "robot:" + robot_id


def transfer_key(run_id: str, task_id: str, phase: str, generation: int) -> str:
    return "%s|%s|%s|%d" % (run_id, task_id, phase, generation)


@dataclass(frozen=True)
class TransferRecord:
    key: str
    transfer_id: str
    item_id: str
    source: str
    target: str
    commit_ns: int


@dataclass(frozen=True)
class CommitResult:
    status: str  # COMMITTED | DUPLICATE | CONFLICT | REJECTED
    record: Optional[TransferRecord] = None
    reason: Optional[str] = None


class Ledger:
    def __init__(self, initial: Dict[str, str]):
        self.owner: Dict[str, str] = {item: station_owner(st)
                                      for item, st in initial.items()}
        self.reserved: Dict[str, str] = {}  # item -> task
        self.records: Dict[str, TransferRecord] = {}
        self.history: List[TransferRecord] = []

    def owner_of(self, item_id: str) -> Optional[str]:
        return self.owner.get(item_id)

    def items_owned_by(self, owner: str) -> List[str]:
        return sorted(i for i, o in self.owner.items() if o == owner)

    def reserve(self, item_id: str, task_id: str) -> bool:
        if self.reserved.get(item_id, task_id) != task_id:
            return False
        self.reserved[item_id] = task_id
        return True

    def unreserve(self, item_id: str, task_id: str) -> None:
        if self.reserved.get(item_id) == task_id:
            del self.reserved[item_id]

    def lookup(self, key: str) -> Optional[TransferRecord]:
        return self.records.get(key)

    def commit(self, key: str, transfer_id: str, item_id: str, source: str,
               target: str, now_ns: int) -> CommitResult:
        stored = self.records.get(key)
        if stored is not None:
            same = (stored.item_id, stored.source, stored.target) == \
                (item_id, source, target)
            if same:
                return CommitResult("DUPLICATE", stored)
            return CommitResult("CONFLICT", stored, "KEY_REUSED_WITH_DIFFERENT_PAYLOAD")
        if self.owner.get(item_id) != source:
            return CommitResult("REJECTED", None, "CUSTODY_MISMATCH")
        record = TransferRecord(key, transfer_id, item_id, source, target, now_ns)
        self.owner[item_id] = target
        self.records[key] = record
        self.history.append(record)
        return CommitResult("COMMITTED", record)
