"""Benchmark layout and seeded workload generation.

Arrivals, task mix, destinations and faults each draw from their own seeded
substream, and the whole trace is generated before the run. A policy therefore
cannot shift the workload by consuming an extra random draw, and a baseline
and a variant given the same seed see identical exogenous inputs.
"""
from __future__ import annotations

import random
from typing import Any, Dict, List

COLUMNS = 6
SPACING_M = 4.0

PROFILES: Dict[str, Dict[str, Any]] = {
    # below fleet capacity: arrivals limit completions
    "nominal": {"rate_per_h": 120.0},
    "low": {"rate_per_h": 60.0},
    # above fleet capacity: the system limits completions
    "saturated": {"rate_per_h": 420.0},
    "burst": {"rate_per_h": 120.0, "burst_every_s": 300.0, "burst_tasks": 18,
              "burst_span_s": 30.0},
    "blocked": {"rate_per_h": 420.0, "block_every_s": 120.0, "block_s": 40.0},
    "retry": {"rate_per_h": 420.0, "nav_fault_every_s": 60.0},
}


def ladder_layout() -> Dict[str, List[Dict[str, Any]]]:
    """Two bidirectional aisles joined by rungs, with docks on short spurs.

        p1   sto1  sto2  sto3  sto4   p2
        |     |     |     |     |     |
        a0 -- a1 -- a2 -- a3 -- a4 -- a5      y = 4
        |     |     |     |     |     |
        b0 -- b1 -- b2 -- b3 -- b4 -- b5      y = 0
        |     |     |     |     |     |
       rcv1  rcv2   p3    p4   shp1  shp2
    """
    nodes: List[Dict[str, Any]] = []
    edges: List[Dict[str, Any]] = []
    for i in range(COLUMNS):
        x = i * SPACING_M
        nodes.append({"id": "a%d" % i, "x_m": x, "y_m": 4.0})
        nodes.append({"id": "b%d" % i, "x_m": x, "y_m": 0.0})
        edges.append({"id": "er%d" % i, "a": "a%d" % i, "b": "b%d" % i})
        if i:
            edges.append({"id": "ea%d" % (i - 1), "a": "a%d" % (i - 1), "b": "a%d" % i})
            edges.append({"id": "eb%d" % (i - 1), "a": "b%d" % (i - 1), "b": "b%d" % i})
    top = ["p1", "sto1", "sto2", "sto3", "sto4", "p2"]
    bottom = ["rcv1", "rcv2", "p3", "p4", "shp1", "shp2"]
    stations: List[Dict[str, Any]] = []
    for i, (t, b) in enumerate(zip(top, bottom)):
        x = i * SPACING_M
        for name, y, aisle in ((t, 6.0, "a%d" % i), (b, -2.0, "b%d" % i)):
            node = {"id": "n_" + name, "x_m": x, "y_m": y}
            if name.startswith("p"):
                node["parking"] = True
            nodes.append(node)
            edges.append({"id": "es_" + name, "a": aisle, "b": "n_" + name})
            if name.startswith("rcv"):
                stations.append({"id": name, "node": "n_" + name, "slots": 1,
                                 "service_s": 3.0, "kind": "receiving"})
            elif name.startswith("sto"):
                stations.append({"id": name, "node": "n_" + name, "slots": 1,
                                 "service_s": 5.0, "kind": "storage"})
            elif name.startswith("shp"):
                stations.append({"id": name, "node": "n_" + name, "slots": 1,
                                 "service_s": 4.0, "kind": "shipping"})
    return {"nodes": nodes, "edges": edges, "stations": stations}


def make_benchmark(seed: int, profile: str = "saturated", fleet: int = 4,
                   window_s: float = 1800.0, warmup_s: float = 120.0) -> Dict[str, Any]:
    if profile not in PROFILES:
        raise ValueError("unknown profile %r" % profile)
    if not 1 <= fleet <= 4:
        raise ValueError("fleet must be between 1 and 4 for this layout")
    cfg = PROFILES[profile]
    layout = ladder_layout()
    racks = [s["id"] for s in layout["stations"] if s["kind"] == "storage"]
    docks = [s["id"] for s in layout["stations"] if s["kind"] == "shipping"]
    receiving = [s["id"] for s in layout["stations"] if s["kind"] == "receiving"]
    horizon = warmup_s + window_s

    r_arrive = random.Random("%d:arrivals" % seed)
    r_mix = random.Random("%d:mix" % seed)
    r_dest = random.Random("%d:destinations" % seed)
    r_fault = random.Random("%d:faults" % seed)

    times: List[float] = []
    t = 0.0
    while True:
        t += r_arrive.expovariate(cfg["rate_per_h"] / 3600.0)
        if t >= horizon:
            break
        times.append(t)
    if "burst_every_s" in cfg:
        start = cfg["burst_every_s"]
        while start < horizon:
            for _ in range(cfg["burst_tasks"]):
                times.append(start + r_arrive.uniform(0.0, cfg["burst_span_s"]))
            start += cfg["burst_every_s"]
        times = sorted(x for x in times if x < horizon)

    tasks: List[Dict[str, Any]] = []
    inventory: List[Dict[str, Any]] = []
    for i, release in enumerate(times):
        tid, item = "t%04d" % i, "tote%04d" % i
        if r_mix.random() < 0.5:
            src = r_dest.choice(receiving)
            tasks.append({"id": tid, "kind": "store", "release_s": round(release, 3),
                          "item_id": item, "source": src,
                          "destination": r_dest.choice(racks),
                          "destination_options": list(racks)})
        else:
            src = r_dest.choice(racks)
            tasks.append({"id": tid, "kind": "retrieve", "release_s": round(release, 3),
                          "item_id": item, "source": src,
                          "destination": r_dest.choice(docks),
                          "destination_options": list(docks)})
        inventory.append({"item_id": item, "station_id": src})

    faults: List[Dict[str, Any]] = []
    robots = ["r%d" % (i + 1) for i in range(fleet)]
    if "block_every_s" in cfg:
        aisle = ["ea%d" % i for i in range(COLUMNS - 1)] + \
                ["eb%d" % i for i in range(COLUMNS - 1)] + \
                ["er%d" % i for i in range(1, COLUMNS - 1)]
        at = cfg["block_every_s"]
        while at < horizon:
            faults.append({"kind": "edge_block", "at_s": round(at, 3),
                           "edge_id": r_fault.choice(aisle),
                           "duration_s": cfg["block_s"]})
            at += cfg["block_every_s"]
    if "nav_fault_every_s" in cfg:
        at = cfg["nav_fault_every_s"]
        while at < horizon:
            robot = r_fault.choice(robots)
            if r_fault.random() < 0.5:
                faults.append({"kind": "nav_abort", "at_s": round(at, 3),
                               "robot_id": robot})
            else:
                faults.append({"kind": "nav_stall", "at_s": round(at, 3),
                               "robot_id": robot, "duration_s": 5.0})
            at += cfg["nav_fault_every_s"]

    return {
        "schema_version": 1,
        "scenario_id": "bench_%s" % profile,
        "description": "Generated benchmark workload, profile %s" % profile,
        "seed": seed,
        "measurement": {"warmup_s": warmup_s, "window_s": window_s, "drain": False},
        "nodes": layout["nodes"],
        "edges": layout["edges"],
        "robots": [{"id": rid, "start_node": "n_p%d" % (i + 1), "tote_capacity": 1}
                   for i, rid in enumerate(robots)],
        "stations": layout["stations"],
        "initial_inventory": inventory,
        "tasks": tasks,
        "faults": faults,
    }
