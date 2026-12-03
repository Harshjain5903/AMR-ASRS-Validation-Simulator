"""Immutable scenario model: world resources, workload and fault schedule.

Units: metres, radians, simulated seconds in the JSON document; integer
nanoseconds everywhere at runtime so joins on ticks are exact.
"""
from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Tuple

NS = 1_000_000_000
SCHEMA_VERSION = 1


def s_to_ns(seconds: float) -> int:
    return int(round(float(seconds) * NS))


def ns_to_s(ns: int) -> float:
    return ns / NS


@dataclass(frozen=True)
class Node:
    id: str
    x: float
    y: float
    parking: bool = False


@dataclass(frozen=True)
class Edge:
    id: str
    a: str
    b: str
    length_m: float
    directed: bool = False  # True: nominal travel a -> b only


@dataclass(frozen=True)
class RobotSpec:
    id: str
    start_node: str
    tote_capacity: int = 1


@dataclass(frozen=True)
class StationSpec:
    id: str
    node: str
    slots: int
    service_s: float
    kind: str = "generic"
    storage_capacity: Optional[int] = None  # None: unbounded


@dataclass(frozen=True)
class TaskSpec:
    id: str
    kind: str
    release_s: float
    item_id: str
    source: str
    destination: str
    destination_options: Tuple[str, ...] = ()
    depends_on: Tuple[str, ...] = ()
    priority: int = 0
    deadline_s: Optional[float] = None

    @property
    def eligible_destinations(self) -> Tuple[str, ...]:
        if self.destination_options:
            return self.destination_options
        return (self.destination,)


@dataclass(frozen=True)
class FaultSpec:
    kind: str
    at_s: float
    params: Tuple[Tuple[str, Any], ...] = ()

    def get(self, key: str, default: Any = None) -> Any:
        for k, v in self.params:
            if k == key:
                return v
        return default


@dataclass(frozen=True)
class RobotModel:
    max_speed_mps: float = 1.0
    accel_mps2: float = 1.0
    decel_mps2: float = 1.0
    max_yaw_rate_rps: float = 1.5
    footprint_radius_m: float = 0.35
    reaction_delay_s: float = 0.2
    wheel_radius_m: float = 0.10
    track_width_m: float = 0.50


@dataclass(frozen=True)
class Measurement:
    warmup_s: float = 0.0
    window_s: float = 120.0
    drain: bool = False
    drain_timeout_s: float = 300.0


@dataclass
class Scenario:
    scenario_id: str
    seed: int
    measurement: Measurement
    nodes: Dict[str, Node]
    edges: Dict[str, Edge]
    robots: List[RobotSpec]
    stations: Dict[str, StationSpec]
    initial_inventory: Dict[str, str]  # item_id -> station_id
    tasks: List[TaskSpec]
    faults: List[FaultSpec]
    robot_model: RobotModel = field(default_factory=RobotModel)
    raw: Dict[str, Any] = field(default_factory=dict, repr=False)
    _adj: Dict[str, List[Tuple[str, str]]] = field(default_factory=dict, repr=False)

    def __post_init__(self) -> None:
        adj: Dict[str, List[Tuple[str, str]]] = {n: [] for n in self.nodes}
        for e in sorted(self.edges.values(), key=lambda e: e.id):
            adj[e.a].append((e.id, e.b))
            if not e.directed:
                adj[e.b].append((e.id, e.a))
        self._adj = adj

    def neighbors(self, node_id: str) -> List[Tuple[str, str]]:
        """Legal nominal moves out of a node as (edge_id, to_node)."""
        return self._adj[node_id]

    def physical_neighbors(self, node_id: str) -> List[Tuple[str, str]]:
        """All edges touching a node regardless of direction."""
        out = []
        for e in sorted(self.edges.values(), key=lambda e: e.id):
            if e.a == node_id:
                out.append((e.id, e.b))
            elif e.b == node_id:
                out.append((e.id, e.a))
        return out

    def station_at(self, node_id: str) -> Optional[StationSpec]:
        for s in self.stations.values():
            if s.node == node_id:
                return s
        return None

    def content_hash(self) -> str:
        return canonical_hash(self.raw)

    def workload_fingerprint(self) -> str:
        """Hash of the exogenous inputs a paired comparison must share."""
        keys = ("nodes", "edges", "robots", "stations", "initial_inventory",
                "tasks", "faults", "measurement", "robot_model", "seed")
        return canonical_hash({k: self.raw.get(k) for k in keys})


def canonical_hash(obj: Any) -> str:
    blob = json.dumps(obj, sort_keys=True, separators=(",", ":")).encode()
    return hashlib.sha256(blob).hexdigest()


def scenario_from_dict(doc: Dict[str, Any]) -> Scenario:
    """Build a Scenario from an already validated document."""
    nodes = {n["id"]: Node(n["id"], float(n["x_m"]), float(n["y_m"]),
                           bool(n.get("parking", False)))
             for n in doc["nodes"]}
    edges = {}
    for e in doc["edges"]:
        a, b = nodes[e["a"]], nodes[e["b"]]
        length = math.hypot(b.x - a.x, b.y - a.y)
        edges[e["id"]] = Edge(e["id"], e["a"], e["b"], length,
                              bool(e.get("directed", False)))
    robots = [RobotSpec(r["id"], r["start_node"], int(r.get("tote_capacity", 1)))
              for r in doc["robots"]]
    stations = {s["id"]: StationSpec(s["id"], s["node"], int(s["slots"]),
                                     float(s["service_s"]),
                                     s.get("kind", "generic"),
                                     s.get("storage_capacity"))
                for s in doc["stations"]}
    inventory = {i["item_id"]: i["station_id"]
                 for i in doc.get("initial_inventory", [])}
    tasks = [TaskSpec(t["id"], t["kind"], float(t["release_s"]), t["item_id"],
                      t["source"], t["destination"],
                      tuple(t.get("destination_options", ())),
                      tuple(t.get("depends_on", ())),
                      int(t.get("priority", 0)), t.get("deadline_s"))
             for t in doc.get("tasks", [])]
    faults = []
    for f in doc.get("faults", []):
        params = tuple(sorted((k, v) for k, v in f.items()
                              if k not in ("kind", "at_s")))
        faults.append(FaultSpec(f["kind"], float(f["at_s"]), params))
    m = doc.get("measurement", {})
    measurement = Measurement(float(m.get("warmup_s", 0.0)),
                              float(m.get("window_s", 120.0)),
                              bool(m.get("drain", False)),
                              float(m.get("drain_timeout_s", 300.0)))
    rm = RobotModel(**doc.get("robot_model", {}))
    return Scenario(doc["scenario_id"], int(doc.get("seed", 0)), measurement,
                    nodes, edges, robots, stations, inventory, tasks, faults,
                    rm, doc)
