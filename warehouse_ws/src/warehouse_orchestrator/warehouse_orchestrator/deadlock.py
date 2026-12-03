"""Wait-for graph cycle detection (Tarjan strongly connected components).

An edge A -> B means waiting robot A's only current continuation needs a
resource held by B. With single-instance exclusive resources a persistent
cycle is a deadlock once planned releases and alternatives are ruled out;
persistence and alternatives are the caller's job. O(V + E).
"""
from __future__ import annotations

from typing import Dict, List, Set


def find_cycles(wait_for: Dict[str, Set[str]]) -> List[List[str]]:
    """Return each blocked group as a sorted list of members, in stable order."""
    index: Dict[str, int] = {}
    low: Dict[str, int] = {}
    on_stack: Set[str] = set()
    stack: List[str] = []
    out: List[List[str]] = []
    counter = [0]

    def strong(v: str) -> None:
        index[v] = low[v] = counter[0]
        counter[0] += 1
        stack.append(v)
        on_stack.add(v)
        for w in sorted(wait_for.get(v, ())):
            if w not in index:
                strong(w)
                low[v] = min(low[v], low[w])
            elif w in on_stack:
                low[v] = min(low[v], index[w])
        if low[v] == index[v]:
            comp = []
            while True:
                w = stack.pop()
                on_stack.discard(w)
                comp.append(w)
                if w == v:
                    break
            if len(comp) > 1 or v in wait_for.get(v, ()):
                out.append(sorted(comp))

    for v in sorted(wait_for):
        if v not in index:
            strong(v)
    out.sort()
    return out
