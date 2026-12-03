"""Route search on the warehouse graph.

Costs are travel times in simulated seconds and are non-negative, so Dijkstra
is exact. A* uses straight-line distance over the maximum speed, which is a
lower bound because every edge costs at least its length over that speed and
all added penalties are non-negative.
"""
from __future__ import annotations

import heapq
import math
from typing import Callable, Collection, Dict, List, Optional, Tuple

from warehouse_scenarios.model import Scenario

Route = List[Tuple[str, str]]  # (edge_id, to_node)
ExtraCost = Callable[[str, str], float]


class Planner:
    def __init__(self, scenario: Scenario):
        self.scenario = scenario
        model = scenario.robot_model
        self.speed = model.max_speed_mps
        # time lost accelerating from rest and braking to rest on each hop
        self.hop_overhead_s = 0.5 * self.speed / model.accel_mps2 + \
            0.5 * self.speed / model.decel_mps2
        self._cache: Dict[Tuple[int, str], Dict[str, float]] = {}
        self._cache_rev = -1

    def edge_cost(self, edge_id: str) -> float:
        return self.scenario.edges[edge_id].length_m / self.speed + self.hop_overhead_s

    def route(self, start: str, goal: str, blocked: Collection[str] = (),
              extra: Optional[ExtraCost] = None,
              heuristic: bool = False) -> Optional[Tuple[float, Route]]:
        """Shortest-time route. Dijkstra with a lazy heap; A* if `heuristic`."""
        if start == goal:
            return 0.0, []
        nodes = self.scenario.nodes
        gx, gy = nodes[goal].x, nodes[goal].y

        def h(node_id: str) -> float:
            if not heuristic:
                return 0.0
            n = nodes[node_id]
            return math.hypot(n.x - gx, n.y - gy) / self.speed

        best: Dict[str, float] = {start: 0.0}
        prev: Dict[str, Tuple[str, str]] = {}
        heap: List[Tuple[float, str]] = [(h(start), start)]
        done = set()
        while heap:
            _, node = heapq.heappop(heap)
            if node in done:
                continue
            if node == goal:
                break
            done.add(node)
            for edge_id, nxt in self.scenario.neighbors(node):
                if edge_id in blocked:
                    continue
                cost = best[node] + self.edge_cost(edge_id)
                if extra is not None:
                    cost += max(0.0, extra(edge_id, nxt))
                if cost < best.get(nxt, math.inf) - 1e-12:
                    best[nxt] = cost
                    prev[nxt] = (edge_id, node)
                    done.discard(nxt)  # reopen if a cheaper label appears
                    heapq.heappush(heap, (cost + h(nxt), nxt))
        if goal not in prev:
            return None
        route: Route = []
        node = goal
        while node != start:
            edge_id, parent = prev[node]
            route.append((edge_id, node))
            node = parent
        route.reverse()
        return best[goal], route

    def travel_time(self, start: str, goal: str, blocked: Collection[str],
                    closure_rev: int) -> float:
        """Static travel-time estimate, cached per closure revision."""
        if closure_rev != self._cache_rev:
            self._cache.clear()
            self._cache_rev = closure_rev
        key = (closure_rev, start)
        table = self._cache.get(key)
        if table is None:
            table = self._all_from(start, blocked)
            self._cache[key] = table
        return table.get(goal, math.inf)

    def _all_from(self, start: str, blocked: Collection[str]) -> Dict[str, float]:
        best: Dict[str, float] = {start: 0.0}
        heap: List[Tuple[float, str]] = [(0.0, start)]
        done = set()
        while heap:
            cost, node = heapq.heappop(heap)
            if node in done:
                continue
            done.add(node)
            for edge_id, nxt in self.scenario.neighbors(node):
                if edge_id in blocked:
                    continue
                c = cost + self.edge_cost(edge_id)
                if c < best.get(nxt, math.inf) - 1e-12:
                    best[nxt] = c
                    heapq.heappush(heap, (c, nxt))
        return best
