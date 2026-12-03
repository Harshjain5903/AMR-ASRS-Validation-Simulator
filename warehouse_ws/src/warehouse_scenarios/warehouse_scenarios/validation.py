"""Three-pass scenario validation (structure, consistency, world agreement).

Every issue carries a JSON field path and an actionable reason so a bad
document is rejected before any workload is launched.
"""
from __future__ import annotations

import json
import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Sequence, Tuple

from .model import SCHEMA_VERSION, Scenario, scenario_from_dict


@dataclass(frozen=True)
class Issue:
    path: str
    message: str

    def __str__(self) -> str:
        return "%s: %s" % (self.path, self.message)


class ScenarioError(ValueError):
    def __init__(self, issues: Sequence[Issue]):
        self.issues = list(issues)
        super().__init__("; ".join(str(i) for i in self.issues))


# ---------------------------------------------------------------- strict JSON

def _no_duplicate_keys(pairs):
    seen = {}
    for k, v in pairs:
        if k in seen:
            raise ScenarioError([Issue("$", "duplicate object key %r" % k)])
        seen[k] = v
    return seen


def _reject_constant(name):
    raise ScenarioError([Issue("$", "non-finite number %s is not allowed" % name)])


def load_strict(text: str) -> Dict[str, Any]:
    """Parse ordinary strict JSON: no NaN/Infinity, no duplicate keys."""
    try:
        doc = json.loads(text, object_pairs_hook=_no_duplicate_keys,
                         parse_constant=_reject_constant)
    except json.JSONDecodeError as exc:
        raise ScenarioError([Issue("$", "malformed JSON: %s" % exc)])
    if not isinstance(doc, dict):
        raise ScenarioError([Issue("$", "top level must be an object")])
    return doc


# ------------------------------------------------------------ pass 1: structure

_NUM = (int, float)

# field -> (type, required)
_TOP = {
    "schema_version": (int, True), "scenario_id": (str, True),
    "seed": (int, True), "measurement": (dict, True), "nodes": (list, True),
    "edges": (list, True), "robots": (list, True), "stations": (list, True),
    "initial_inventory": (list, False), "tasks": (list, False),
    "faults": (list, False), "robot_model": (dict, False),
    "description": (str, False),
}
_MEASUREMENT = {"warmup_s": (_NUM, False), "window_s": (_NUM, True),
                "drain": (bool, False), "drain_timeout_s": (_NUM, False)}
_NODE = {"id": (str, True), "x_m": (_NUM, True), "y_m": (_NUM, True),
         "parking": (bool, False)}
_EDGE = {"id": (str, True), "a": (str, True), "b": (str, True),
         "directed": (bool, False)}
_ROBOT = {"id": (str, True), "start_node": (str, True),
          "tote_capacity": (int, False)}
_STATION = {"id": (str, True), "node": (str, True), "slots": (int, True),
            "service_s": (_NUM, True), "kind": (str, False),
            "storage_capacity": (int, False)}
_INVENTORY = {"item_id": (str, True), "station_id": (str, True)}
_TASK = {"id": (str, True), "kind": (str, True), "release_s": (_NUM, True),
         "item_id": (str, True), "source": (str, True),
         "destination": (str, True), "destination_options": (list, False),
         "depends_on": (list, False), "priority": (int, False),
         "deadline_s": (_NUM, False)}
_ROBOT_MODEL = {k: (_NUM, False) for k in (
    "max_speed_mps", "accel_mps2", "decel_mps2", "max_yaw_rate_rps",
    "footprint_radius_m", "reaction_delay_s", "wheel_radius_m",
    "track_width_m")}

TASK_KINDS = ("store", "retrieve", "move")
STATION_KINDS = ("generic", "receiving", "storage", "shipping")

# fault kind -> {param: (type, required)}
FAULT_KINDS: Dict[str, Dict[str, Tuple[Any, bool]]] = {
    "edge_block": {"edge_id": (str, True), "duration_s": (_NUM, True)},
    "edge_obstacle": {"edge_id": (str, True), "duration_s": (_NUM, True),
                      "position": (_NUM, False)},
    "station_offline": {"station_id": (str, True), "duration_s": (_NUM, True)},
    "nav_abort": {"robot_id": (str, True)},
    "nav_reject": {"robot_id": (str, True), "count": (int, False)},
    "nav_stall": {"robot_id": (str, True), "duration_s": (_NUM, True)},
    "odom_dropout": {"robot_id": (str, True), "duration_s": (_NUM, True)},
    "ack_lost": {"station_id": (str, True)},
    "ack_duplicate": {"station_id": (str, True)},
    "invalid_station_update": {"variant": (str, True),
                               "station_id": (str, False)},
    "stale_nav_result": {"robot_id": (str, True)},
    "prior_epoch_result": {"robot_id": (str, True)},
    "stop": {"scope": (str, False), "duration_s": (_NUM, True),
             "auto_resume": (bool, False), "reason": (str, False)},
    "task_cancel": {"task_id": (str, True)},
    "clock_stall": {},
}
INVALID_UPDATE_VARIANTS = ("wrong_station", "wrong_item", "wrong_task",
                           "stale_generation", "wrong_phase", "wrong_slot")


def _is_type(value: Any, typ: Any) -> bool:
    if isinstance(value, bool):
        return typ is bool
    return isinstance(value, typ)


def _check_object(obj: Any, spec: Dict[str, Tuple[Any, bool]], path: str,
                  issues: List[Issue]) -> bool:
    if not isinstance(obj, dict):
        issues.append(Issue(path, "expected an object"))
        return False
    ok = True
    for key, (typ, required) in spec.items():
        if key not in obj:
            if required:
                issues.append(Issue("%s.%s" % (path, key), "required field is missing"))
                ok = False
            continue
        value = obj[key]
        if not _is_type(value, typ):
            issues.append(Issue("%s.%s" % (path, key),
                                "wrong type %s" % type(value).__name__))
            ok = False
        elif isinstance(value, float) and not math.isfinite(value):
            issues.append(Issue("%s.%s" % (path, key), "must be finite"))
            ok = False
    for key in obj:
        if key not in spec:  # unknown fields are errors by explicit decision
            issues.append(Issue("%s.%s" % (path, key), "unknown field"))
            ok = False
    return ok


def _unique_ids(items: List[Any], path: str, issues: List[Issue],
                key: str = "id") -> None:
    seen = set()
    for i, item in enumerate(items):
        if isinstance(item, dict) and isinstance(item.get(key), str):
            if item[key] in seen:
                issues.append(Issue("%s[%d].%s" % (path, i, key),
                                    "duplicate id %r" % item[key]))
            seen.add(item[key])


def _nonneg(obj, key, path, issues, strict=False):
    if key in obj and _is_type(obj[key], _NUM):
        if obj[key] < 0 or (strict and obj[key] <= 0):
            issues.append(Issue("%s.%s" % (path, key),
                                "must be %s" % ("positive" if strict else "non-negative")))


def validate_structure(doc: Dict[str, Any]) -> List[Issue]:
    issues: List[Issue] = []
    if not _check_object(doc, _TOP, "$", issues):
        return issues
    if doc["schema_version"] != SCHEMA_VERSION:
        issues.append(Issue("$.schema_version",
                            "unsupported version %r, expected %d"
                            % (doc["schema_version"], SCHEMA_VERSION)))
    if _check_object(doc["measurement"], _MEASUREMENT, "$.measurement", issues):
        _nonneg(doc["measurement"], "warmup_s", "$.measurement", issues)
        _nonneg(doc["measurement"], "window_s", "$.measurement", issues, True)
        _nonneg(doc["measurement"], "drain_timeout_s", "$.measurement", issues, True)
    if "robot_model" in doc and _check_object(doc["robot_model"], _ROBOT_MODEL,
                                              "$.robot_model", issues):
        for k in doc["robot_model"]:
            _nonneg(doc["robot_model"], k, "$.robot_model", issues,
                    strict=(k != "reaction_delay_s"))
    for name, spec in (("nodes", _NODE), ("edges", _EDGE), ("robots", _ROBOT),
                       ("stations", _STATION), ("tasks", _TASK)):
        items = doc.get(name, [])
        for i, item in enumerate(items):
            _check_object(item, spec, "$.%s[%d]" % (name, i), issues)
        _unique_ids(items, "$." + name, issues)
    for i, item in enumerate(doc.get("initial_inventory", [])):
        _check_object(item, _INVENTORY, "$.initial_inventory[%d]" % i, issues)
    _unique_ids(doc.get("initial_inventory", []), "$.initial_inventory", issues,
                "item_id")
    for i, s in enumerate(doc["stations"]):
        if not isinstance(s, dict):
            continue
        p = "$.stations[%d]" % i
        _nonneg(s, "slots", p, issues, True)
        _nonneg(s, "service_s", p, issues, True)
        _nonneg(s, "storage_capacity", p, issues, True)
        if isinstance(s.get("kind"), str) and s["kind"] not in STATION_KINDS:
            issues.append(Issue(p + ".kind", "unknown station kind %r" % s["kind"]))
    for i, r in enumerate(doc["robots"]):
        if isinstance(r, dict):
            _nonneg(r, "tote_capacity", "$.robots[%d]" % i, issues, True)
    for i, t in enumerate(doc.get("tasks", [])):
        if not isinstance(t, dict):
            continue
        p = "$.tasks[%d]" % i
        _nonneg(t, "release_s", p, issues)
        _nonneg(t, "deadline_s", p, issues, True)
        if isinstance(t.get("kind"), str) and t["kind"] not in TASK_KINDS:
            issues.append(Issue(p + ".kind", "unknown task kind %r" % t["kind"]))
        for key in ("depends_on", "destination_options"):
            for j, v in enumerate(t.get(key, []) if isinstance(t.get(key), list) else []):
                if not isinstance(v, str):
                    issues.append(Issue("%s.%s[%d]" % (p, key, j), "expected a string id"))
    for i, f in enumerate(doc.get("faults", [])):
        p = "$.faults[%d]" % i
        if not isinstance(f, dict):
            issues.append(Issue(p, "expected an object"))
            continue
        kind = f.get("kind")
        if kind not in FAULT_KINDS:
            issues.append(Issue(p + ".kind", "unknown fault kind %r" % (kind,)))
            continue
        spec = dict(FAULT_KINDS[kind])
        spec.update({"kind": (str, True), "at_s": (_NUM, True)})
        if _check_object(f, spec, p, issues):
            _nonneg(f, "at_s", p, issues)
            _nonneg(f, "duration_s", p, issues, True)
            if kind == "invalid_station_update" and \
                    f["variant"] not in INVALID_UPDATE_VARIANTS:
                issues.append(Issue(p + ".variant", "unknown variant %r" % f["variant"]))
            if "position" in f and not (0.0 < f["position"] < 1.0):
                issues.append(Issue(p + ".position", "must lie strictly between 0 and 1"))
    return issues


# -------------------------------------------------------- pass 2: consistency

def _reachable(doc: Dict[str, Any], start: str) -> set:
    adj: Dict[str, List[str]] = {n["id"]: [] for n in doc["nodes"]}
    for e in doc["edges"]:
        adj[e["a"]].append(e["b"])
        if not e.get("directed", False):
            adj[e["b"]].append(e["a"])
    seen, stack = {start}, [start]
    while stack:
        for nxt in adj[stack.pop()]:
            if nxt not in seen:
                seen.add(nxt)
                stack.append(nxt)
    return seen


def validate_consistency(doc: Dict[str, Any]) -> List[Issue]:
    issues: List[Issue] = []
    nodes = {n["id"] for n in doc["nodes"]}
    edges = {e["id"] for e in doc["edges"]}
    robots = {r["id"] for r in doc["robots"]}
    stations = {s["id"]: s for s in doc["stations"]}
    tasks = {t["id"]: t for t in doc.get("tasks", [])}

    coords = {}
    for i, n in enumerate(doc["nodes"]):
        key = (n["x_m"], n["y_m"])
        if key in coords:
            issues.append(Issue("$.nodes[%d]" % i, "same position as node %r" % coords[key]))
        coords[key] = n["id"]
    for i, e in enumerate(doc["edges"]):
        for end in ("a", "b"):
            if e[end] not in nodes:
                issues.append(Issue("$.edges[%d].%s" % (i, end),
                                    "unknown endpoint node %r" % e[end]))
        if e["a"] == e["b"]:
            issues.append(Issue("$.edges[%d]" % i, "edge endpoints must differ"))
    if issues:
        return issues  # graph is unusable; later checks would only add noise

    starts = {}
    for i, r in enumerate(doc["robots"]):
        if r["start_node"] not in nodes:
            issues.append(Issue("$.robots[%d].start_node" % i,
                                "unknown node %r" % r["start_node"]))
        elif r["start_node"] in starts:
            issues.append(Issue("$.robots[%d].start_node" % i,
                                "start pose already used by robot %r" % starts[r["start_node"]]))
        starts[r["start_node"]] = r["id"]
    station_nodes = {}
    for i, s in enumerate(doc["stations"]):
        if s["node"] not in nodes:
            issues.append(Issue("$.stations[%d].node" % i, "unknown node %r" % s["node"]))
        elif s["node"] in station_nodes:
            issues.append(Issue("$.stations[%d].node" % i,
                                "node already hosts station %r" % station_nodes[s["node"]]))
        station_nodes[s["node"]] = s["id"]
    counts: Dict[str, int] = {}
    for i, inv in enumerate(doc.get("initial_inventory", [])):
        if inv["station_id"] not in stations:
            issues.append(Issue("$.initial_inventory[%d].station_id" % i,
                                "unknown station %r" % inv["station_id"]))
        counts[inv["station_id"]] = counts.get(inv["station_id"], 0) + 1
    for sid, n in counts.items():
        cap = stations.get(sid, {}).get("storage_capacity")
        if cap is not None and n > cap:
            issues.append(Issue("$.initial_inventory",
                                "station %r starts with %d items over capacity %d" % (sid, n, cap)))
    inventory = {i["item_id"]: i["station_id"] for i in doc.get("initial_inventory", [])}

    for i, t in enumerate(doc.get("tasks", [])):
        p = "$.tasks[%d]" % i
        for key in ("source", "destination"):
            if t[key] not in stations:
                issues.append(Issue("%s.%s" % (p, key), "unknown station %r" % t[key]))
        for j, d in enumerate(t.get("destination_options", [])):
            if d not in stations:
                issues.append(Issue("%s.destination_options[%d]" % (p, j),
                                    "unknown station %r" % d))
        opts = t.get("destination_options", [])
        if opts and t["destination"] not in opts:
            issues.append(Issue(p + ".destination",
                                "primary destination must be one of destination_options"))
        if t["source"] == t["destination"] or t["source"] in opts:
            issues.append(Issue(p + ".destination", "source and destination must differ"))
        for j, d in enumerate(t.get("depends_on", [])):
            if d not in tasks:
                issues.append(Issue("%s.depends_on[%d]" % (p, j), "unknown task %r" % d))
        # Without a dependency the item must already be at the source; a later
        # task may rely on an earlier handoff, which the runtime gate handles.
        if not t.get("depends_on"):
            if inventory.get(t["item_id"]) != t["source"]:
                issues.append(Issue(p + ".item_id",
                                    "item %r is not in initial inventory at source %r"
                                    % (t["item_id"], t["source"])))
        elif t["item_id"] not in inventory:
            issues.append(Issue(p + ".item_id", "unknown item %r" % t["item_id"]))

    # dependency cycles
    state: Dict[str, int] = {}

    def visit(tid: str, trail: List[str]) -> None:
        state[tid] = 1
        for dep in tasks[tid].get("depends_on", []):
            if dep not in tasks:
                continue
            if state.get(dep) == 1:
                issues.append(Issue("$.tasks", "dependency cycle: %s"
                                    % " -> ".join(trail + [tid, dep])))
            elif dep not in state:
                visit(dep, trail + [tid])
        state[tid] = 2

    for tid in sorted(tasks):
        if tid not in state:
            visit(tid, [])

    for i, f in enumerate(doc.get("faults", [])):
        p = "$.faults[%d]" % i
        for key, universe in (("edge_id", edges), ("station_id", stations),
                              ("robot_id", robots), ("task_id", tasks)):
            if key in f and f[key] not in universe:
                issues.append(Issue("%s.%s" % (p, key), "unknown resource %r" % f[key]))
        if f["kind"] == "stop" and f.get("scope", "all") != "all" \
                and f["scope"] not in robots:
            issues.append(Issue(p + ".scope", "unknown robot %r" % f["scope"]))
    if issues:
        return issues

    # nominal static reachability: some robot must be able to serve each task
    reach_cache: Dict[str, set] = {}

    def reach(n: str) -> set:
        if n not in reach_cache:
            reach_cache[n] = _reachable(doc, n)
        return reach_cache[n]

    for i, t in enumerate(doc.get("tasks", [])):
        src = stations[t["source"]]["node"]
        if not any(src in reach(r["start_node"]) for r in doc["robots"]):
            issues.append(Issue("$.tasks[%d].source" % i,
                                "no robot can reach station %r in the nominal graph" % t["source"]))
        for d in (t.get("destination_options") or [t["destination"]]):
            if stations[d]["node"] not in reach(src):
                issues.append(Issue("$.tasks[%d].destination" % i,
                                    "station %r is unreachable from source %r" % (d, t["source"])))
    return issues


# ---------------------------------------------------- pass 3: world agreement

def _pose(text: Optional[str]) -> Tuple[float, float, float]:
    vals = [float(v) for v in (text or "0 0 0 0 0 0").split()]
    vals += [0.0] * (6 - len(vals))
    return vals[0], vals[1], vals[5]


def _segment_hits_box(p0, p1, cx, cy, hx, hy, yaw) -> bool:
    """Segment vs. oriented box (slab method in the box frame)."""
    c, s = math.cos(-yaw), math.sin(-yaw)

    def local(p):
        dx, dy = p[0] - cx, p[1] - cy
        return dx * c - dy * s, dx * s + dy * c

    (x0, y0), (x1, y1) = local(p0), local(p1)
    t0, t1 = 0.0, 1.0
    for start, delta, half in ((x0, x1 - x0, hx), (y0, y1 - y0, hy)):
        if abs(delta) < 1e-12:
            if abs(start) > half:
                return False
            continue
        ta, tb = (-half - start) / delta, (half - start) / delta
        if ta > tb:
            ta, tb = tb, ta
        t0, t1 = max(t0, ta), min(t1, tb)
        if t0 > t1:
            return False
    return True


def validate_world(scenario: Scenario, sdf_text: str,
                   pose_tolerance_m: float = 0.05) -> List[Issue]:
    """Check the SDF world agrees with the scenario graph.

    A graph path across an SDF wall is a configuration error even though the
    graph search itself would succeed.
    """
    issues: List[Issue] = []
    try:
        root = ET.fromstring(sdf_text)
    except ET.ParseError as exc:
        return [Issue("world", "SDF is not well-formed XML: %s" % exc)]
    world = root.find("world")
    if world is None:
        return [Issue("world", "SDF has no <world> element")]
    inflate = scenario.robot_model.footprint_radius_m
    walls = []
    placed: Dict[str, Tuple[float, float, float]] = {}
    for model in list(world.findall("model")) + list(world.findall("include")):
        name = model.get("name") or (model.findtext("name") or "")
        x, y, yaw = _pose(model.findtext("pose"))
        placed[name] = (x, y, yaw)
        if name.startswith("wall"):
            size = model.findtext(".//collision/geometry/box/size")
            if size is None:
                issues.append(Issue("world.model[%s]" % name, "wall has no box collision"))
                continue
            sx, sy = [float(v) for v in size.split()][:2]
            walls.append((name, x, y, sx / 2 + inflate, sy / 2 + inflate, yaw))
    for edge in scenario.edges.values():
        a, b = scenario.nodes[edge.a], scenario.nodes[edge.b]
        for name, cx, cy, hx, hy, yaw in walls:
            if _segment_hits_box((a.x, a.y), (b.x, b.y), cx, cy, hx, hy, yaw):
                issues.append(Issue("$.edges[%s]" % edge.id,
                                    "path crosses wall %r in the world (footprint %.2f m)"
                                    % (name, inflate)))
    for robot in scenario.robots:
        node = scenario.nodes[robot.start_node]
        if robot.id not in placed:
            issues.append(Issue("world", "robot %r has no model in the world" % robot.id))
            continue
        x, y, _ = placed[robot.id]
        if math.hypot(x - node.x, y - node.y) > pose_tolerance_m:
            issues.append(Issue("world.model[%s]" % robot.id,
                                "pose (%.2f, %.2f) does not match start node %r"
                                % (x, y, robot.start_node)))
    return issues


# ----------------------------------------------------------------- entry points

def validate_document(doc: Dict[str, Any]) -> List[Issue]:
    issues = validate_structure(doc)
    if issues:
        return issues
    return validate_consistency(doc)


def scenario_from_document(doc: Dict[str, Any]) -> Scenario:
    issues = validate_document(doc)
    if issues:
        raise ScenarioError(issues)
    return scenario_from_dict(doc)


def load_scenario(path: str) -> Scenario:
    with open(path, "r", encoding="utf-8") as fh:
        return scenario_from_document(load_strict(fh.read()))
