"""Traffic coordinator: graph-edge and node occupancy, closures.

A grant is a promise about occupancy and is taken atomically for an edge
together with its exit node, so opposing traffic is never admitted into a
single-capacity lane with nowhere to go. Releasing an occupied resource
requires confirmed physical clearance; that decision belongs to the caller.
"""
from __future__ import annotations

from typing import Dict, Iterable, List, Optional, Set


def edge_res(edge_id: str) -> str:
    return "edge:" + edge_id


def node_res(node_id: str) -> str:
    return "node:" + node_id


class Traffic:
    def __init__(self) -> None:
        self.holder: Dict[str, str] = {}      # resource -> robot (capacity 1)
        self.blocked: Dict[str, str] = {}     # edge_id -> reason
        self.closure_rev = 0

    # occupancy --------------------------------------------------------
    def holder_of(self, resource: str) -> Optional[str]:
        return self.holder.get(resource)

    def held_by(self, robot_id: str) -> Set[str]:
        return {res for res, who in self.holder.items() if who == robot_id}

    def conflicts(self, robot_id: str, resources: Iterable[str]) -> List[str]:
        return [res for res in resources
                if self.holder.get(res, robot_id) != robot_id]

    def acquire(self, robot_id: str, resources: Iterable[str]) -> bool:
        """All-or-nothing; already held resources are fine."""
        resources = list(resources)
        if self.conflicts(robot_id, resources):
            return False
        for res in resources:
            self.holder[res] = robot_id
        return True

    def release(self, robot_id: str, resource: str) -> bool:
        if self.holder.get(resource) == robot_id:
            del self.holder[resource]
            return True
        return False

    # closures ---------------------------------------------------------
    def block(self, edge_id: str, reason: str) -> bool:
        if edge_id in self.blocked:
            return False
        self.blocked[edge_id] = reason
        self.closure_rev += 1
        return True

    def unblock(self, edge_id: str) -> bool:
        if edge_id not in self.blocked:
            return False
        del self.blocked[edge_id]
        self.closure_rev += 1
        return True

    def is_blocked(self, edge_id: str) -> bool:
        return edge_id in self.blocked
