"""Small fixtures for building scenarios and engines in tests."""
from __future__ import annotations

from typing import Any, Dict, Iterable, List, Optional

from warehouse_scenarios import scenario_from_document

from .engine import HeadlessEngine
from .policy import get_policy


def make_doc(nodes: Dict[str, tuple], edges: Iterable[tuple], robots: Dict[str, str],
             stations: Dict[str, tuple], inventory: Dict[str, str],
             tasks: List[Dict[str, Any]], faults: Iterable[Dict[str, Any]] = (),
             window_s: float = 120.0, drain: bool = False,
             robot_model: Optional[Dict[str, float]] = None,
             scenario_id: str = "fixture", seed: int = 1) -> Dict[str, Any]:
    """nodes: id -> (x, y[, parking]); edges: (id, a, b[, directed]);
    stations: id -> (node, service_s[, slots[, storage_capacity]])."""
    doc: Dict[str, Any] = {
        "schema_version": 1, "scenario_id": scenario_id, "seed": seed,
        "measurement": {"warmup_s": 0, "window_s": window_s, "drain": drain},
        "nodes": [], "edges": [], "robots": [], "stations": [],
        "initial_inventory": [{"item_id": i, "station_id": s}
                              for i, s in inventory.items()],
        "tasks": [], "faults": list(faults),
    }
    for node_id, spec in nodes.items():
        node = {"id": node_id, "x_m": spec[0], "y_m": spec[1]}
        if len(spec) > 2 and spec[2]:
            node["parking"] = True
        doc["nodes"].append(node)
    for spec in edges:
        edge = {"id": spec[0], "a": spec[1], "b": spec[2]}
        if len(spec) > 3 and spec[3]:
            edge["directed"] = True
        doc["edges"].append(edge)
    for robot_id, node_id in robots.items():
        doc["robots"].append({"id": robot_id, "start_node": node_id})
    for station_id, spec in stations.items():
        station = {"id": station_id, "node": spec[0], "service_s": spec[1],
                   "slots": spec[2] if len(spec) > 2 else 1}
        if len(spec) > 3:
            station["storage_capacity"] = spec[3]
        doc["stations"].append(station)
    for task in tasks:
        full = {"kind": "move", "release_s": 0}
        full.update(task)
        doc["tasks"].append(full)
    if robot_model:
        doc["robot_model"] = robot_model
    return doc


def make_engine(doc: Dict[str, Any], policy: str = "baseline",
                overrides: Optional[Dict[str, Any]] = None, **kwargs: Any) -> HeadlessEngine:
    scenario = scenario_from_document(doc)
    kwargs.setdefault("check_invariants", True)
    engine = HeadlessEngine(scenario, get_policy(policy, **(overrides or {})), **kwargs)
    engine.start()
    return engine


def names(engine: HeadlessEngine, *wanted: str) -> List[Dict[str, Any]]:
    return [e for e in engine.log.events if e["event"] in wanted]


def first(engine: HeadlessEngine, name: str, **match: Any) -> Optional[Dict[str, Any]]:
    for e in engine.log.events:
        if e["event"] == name and all(e.get(k) == v for k, v in match.items()):
            return e
    return None


# A straight line: receiving dock, a junction, a storage dock.
def line_doc(tasks: Optional[List[Dict[str, Any]]] = None, robot_at: str = "in",
             faults: Iterable[Dict[str, Any]] = (), **kwargs: Any) -> Dict[str, Any]:
    if tasks is None:
        tasks = [{"id": "t1", "item_id": "tote1", "source": "receiving",
                  "destination": "storage"}]
    items = {t["item_id"]: t["source"] for t in tasks if not t.get("depends_on")}
    return make_doc(
        nodes={"in": (0, 0), "j": (4, 0), "rack": (8, 0)},
        edges=[("e1", "in", "j"), ("e2", "j", "rack")],
        robots={"r1": robot_at},
        stations={"receiving": ("in", 2.0), "storage": ("rack", 4.0)},
        inventory=items, tasks=tasks, faults=faults, **kwargs)
