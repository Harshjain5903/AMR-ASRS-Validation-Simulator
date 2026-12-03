"""Scenario validation, schedule ordering and world agreement (case T26)."""
import copy
import glob
import json
import os

import pytest

from warehouse_scenarios import (ScenarioError, build_schedule, load_scenario,
                                 load_strict, scenario_from_document,
                                 validate_document, validate_world)
from warehouse_scenarios.generate import PROFILES, make_benchmark

HERE = os.path.dirname(__file__)
REFERENCE = os.path.join(HERE, "..", "scenarios", "store_then_retrieve.json")


@pytest.fixture
def doc():
    with open(REFERENCE) as fh:
        return json.load(fh)


def problems(document):
    return {i.path: i.message for i in validate_document(document)}


def test_shipped_scenarios_validate():
    paths = glob.glob(os.path.join(HERE, "..", "scenarios", "*.json"))
    assert paths
    for path in paths:
        scenario = load_scenario(path)
        assert scenario.tasks and scenario.robots


def test_reference_scenario_geometry(doc):
    scenario = scenario_from_document(doc)
    assert scenario.edges["e1"].length_m == pytest.approx(4.0)
    assert scenario.edges["e3"].length_m == pytest.approx(3.0)
    assert sorted(n for _, n in scenario.neighbors("j")) == ["bay", "in", "rack"]
    assert len(scenario.content_hash()) == 64


# ------------------------------------------------------------ T26 structure
def test_t26_duplicate_ids_are_rejected_with_a_path(doc):
    doc["nodes"].append(dict(doc["nodes"][0]))
    found = problems(doc)
    assert "$.nodes[5].id" in found and "duplicate" in found["$.nodes[5].id"]


def test_t26_negative_service_time(doc):
    doc["stations"][1]["service_s"] = -4
    assert problems(doc) == {"$.stations[1].service_s": "must be positive"}


def test_t26_unknown_field_and_wrong_type(doc):
    doc["robots"][0]["colour"] = "red"
    doc["stations"][0]["slots"] = 1.5
    found = problems(doc)
    assert found["$.robots[0].colour"] == "unknown field"
    assert "wrong type" in found["$.stations[0].slots"]


def test_t26_missing_required_field(doc):
    del doc["tasks"][0]["item_id"]
    assert problems(doc) == {"$.tasks[0].item_id": "required field is missing"}


def test_t26_unsupported_version_and_enum(doc):
    doc["schema_version"] = 2
    doc["tasks"][0]["kind"] = "teleport"
    doc["faults"][0]["kind"] = "earthquake"
    found = problems(doc)
    assert "$.schema_version" in found and "$.tasks[0].kind" in found
    assert "$.faults[0].kind" in found


def test_t26_strict_json_rejects_duplicate_keys_and_non_finite():
    with pytest.raises(ScenarioError, match="duplicate object key"):
        load_strict('{"seed": 1, "seed": 2}')
    with pytest.raises(ScenarioError, match="non-finite"):
        load_strict('{"seed": NaN}')
    with pytest.raises(ScenarioError, match="malformed JSON"):
        load_strict('{"seed": ')


# ---------------------------------------------------------- T26 consistency
def test_t26_unknown_edge_endpoint(doc):
    doc["edges"][0]["b"] = "nowhere"
    assert "unknown endpoint" in problems(doc)["$.edges[0].b"]


def test_t26_dependency_cycle(doc):
    doc["tasks"][0]["depends_on"] = ["t2"]
    assert any("dependency cycle" in m for m in problems(doc).values())


def test_t26_item_must_be_at_source_unless_a_dependency_supplies_it(doc):
    assert problems(doc) == {}  # t2 relies on t1's handoff: allowed
    doc["tasks"][1]["depends_on"] = []
    assert "not in initial inventory" in problems(doc)["$.tasks[1].item_id"]


def test_t26_unknown_fault_resource_and_shared_start_pose(doc):
    doc["faults"][0]["edge_id"] = "e99"
    doc["robots"].append({"id": "r2", "start_node": "in"})
    found = problems(doc)
    assert "unknown resource" in found["$.faults[0].edge_id"]
    assert "already used" in found["$.robots[1].start_node"]


def test_t26_unreachable_destination(doc):
    doc["edges"] = [e for e in doc["edges"] if e["id"] in ("e1", "e3")]
    doc["faults"] = []
    assert any("unreachable" in m for m in problems(doc).values())


def test_directed_edges_limit_reachability(doc):
    for edge in doc["edges"]:
        edge["directed"] = True  # in->j->rack and j->bay->out->rack only
    found = problems(doc)
    assert any("unreachable" in m for m in found.values())  # rack cannot reach out


def test_load_scenario_raises_with_all_issues(tmp_path, doc):
    doc["stations"][0]["service_s"] = 0
    path = tmp_path / "bad.json"
    path.write_text(json.dumps(doc))
    with pytest.raises(ScenarioError) as info:
        load_scenario(str(path))
    assert info.value.issues[0].path == "$.stations[0].service_s"


# ------------------------------------------------------------------ schedule
def test_equal_time_items_have_a_stable_priority(doc):
    doc["faults"] = [
        {"kind": "stop", "at_s": 40, "duration_s": 0.5},
        {"kind": "edge_block", "at_s": 39.5, "edge_id": "e2", "duration_s": 0.5},
    ]
    schedule = build_schedule(scenario_from_document(doc))
    at_40 = [i.action for i in schedule if i.at_ns == 40_000_000_000]
    # stop injected first, then the closure clears, then the task is released
    assert at_40 == ["stop", "edge_block:clear", "release"]
    assert [i.at_ns for i in schedule] == sorted(i.at_ns for i in schedule)
    tail = [i.action for i in schedule if i.at_ns == 40_500_000_000]
    assert tail == ["stop:clear", "stop:resume"]


def test_fault_window_is_half_open(doc):
    schedule = build_schedule(scenario_from_document(doc))
    block = [i for i in schedule if i.action.startswith("edge_block")]
    assert [i.at_ns for i in block] == [6_000_000_000, 24_000_000_000]


# ----------------------------------------------------------- world agreement
WORLD = """<sdf version="1.9"><world name="w">
  <model name="wall_a"><static>true</static><pose>{wall} 0 0 0</pose>
    <link name="l"><collision name="c"><geometry><box><size>0.2 2.0 1</size></box>
    </geometry></collision></link></model>
  <include><uri>model://amr</uri><name>r1</name><pose>{robot} 0 0 0</pose></include>
</world></sdf>"""


def test_world_agrees(doc):
    scenario = scenario_from_document(doc)
    assert validate_world(scenario, WORLD.format(wall="6 5.5", robot="0 0")) == []


def test_graph_path_through_a_wall_is_a_configuration_error(doc):
    scenario = scenario_from_document(doc)
    issues = validate_world(scenario, WORLD.format(wall="6 0", robot="0 0"))
    assert [i.path for i in issues] == ["$.edges[e2]"]
    assert "crosses wall" in issues[0].message


def test_robot_pose_must_match_start_node(doc):
    scenario = scenario_from_document(doc)
    issues = validate_world(scenario, WORLD.format(wall="6 5.5", robot="1 0"))
    assert "does not match start node" in issues[0].message
    assert validate_world(scenario, "<sdf><world>")[0].path == "world"


# ---------------------------------------------------------------- generator
@pytest.mark.parametrize("profile", sorted(PROFILES))
def test_generated_workloads_validate(profile):
    document = make_benchmark(3, profile, window_s=300)
    scenario = scenario_from_document(load_strict(json.dumps(document)))
    assert len(scenario.robots) == 4 and len(scenario.tasks) > 0


def test_generation_is_seeded_and_substreams_are_independent():
    a, b = make_benchmark(11, "saturated"), make_benchmark(11, "saturated")
    assert a == b
    assert make_benchmark(12, "saturated")["tasks"] != a["tasks"]
    # adding faults draws from its own stream and leaves the workload untouched
    blocked = make_benchmark(11, "blocked")
    assert blocked["tasks"] == a["tasks"] and blocked["faults"] and not a["faults"]


def test_workload_fingerprint_ignores_only_the_label():
    document = make_benchmark(11, "saturated", window_s=300)
    base = scenario_from_document(document).workload_fingerprint()
    relabelled = copy.deepcopy(document)
    relabelled["scenario_id"] = "other_name"
    assert scenario_from_document(relabelled).workload_fingerprint() == base
    changed = copy.deepcopy(document)
    changed["tasks"][0]["release_s"] += 1
    changed["tasks"].sort(key=lambda t: t["release_s"])
    assert scenario_from_document(changed).workload_fingerprint() != base
