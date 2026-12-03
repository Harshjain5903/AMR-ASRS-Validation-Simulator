"""Structured event log: one JSON object per line, ordered by sequence."""
from __future__ import annotations

import json
from typing import Any, Callable, Dict, List, Optional

SCHEMA_VERSION = 1


class EventLog:
    """Authoritative ordered record of accepted transitions and audit events.

    `seq` is a monotonic sequence number assigned by the single transition
    owner; independent messages with equal simulated timestamps still have a
    total order here.
    """

    def __init__(self, run_id: str, path: Optional[str] = None,
                 keep_in_memory: bool = True):
        self.run_id = run_id
        self.seq = 0
        self.events: List[Dict[str, Any]] = []
        self.listeners: List[Callable[[Dict[str, Any]], None]] = []
        self._keep = keep_in_memory
        self._fh = open(path, "w", encoding="utf-8") if path else None

    def emit(self, sim_ns: int, event: str, **fields: Any) -> Dict[str, Any]:
        self.seq += 1
        record: Dict[str, Any] = {"schema_version": SCHEMA_VERSION,
                                  "run_id": self.run_id, "seq": self.seq,
                                  "sim_ns": int(sim_ns), "event": event}
        for key, value in fields.items():
            if value is not None:
                record[key] = value
        if self._keep:
            self.events.append(record)
        if self._fh:
            self._fh.write(json.dumps(record, separators=(",", ":")) + "\n")
        for listener in self.listeners:
            listener(record)
        return record

    def of(self, *names: str) -> List[Dict[str, Any]]:
        return [e for e in self.events if e["event"] in names]

    def flush(self) -> None:
        if self._fh:
            self._fh.flush()

    def close(self) -> None:
        if self._fh:
            self._fh.close()
            self._fh = None
