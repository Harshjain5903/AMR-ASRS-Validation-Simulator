"""Validation and fault-injection matrix (reference cases T01-T30).

Assertions target durable properties: state transitions, custody, slot and
occupancy limits, and explicit simulated-time bounds. Every engine here runs
with the invariant checker on after each tick, so slot over-allocation,
double custody, double assignment or a second completion fails any test.
Cases T25 and T26 live with the analysis and scenario packages.
"""
import os

import pytest

from warehouse_analysis import compare, summarize
from warehouse_orchestrator.engine import HeadlessEngine
from warehouse_orchestrator.kinematic_backend import KinematicBackend
from warehouse_orchestrator.messages import (SUCCEEDED, NavResult, StopResume,
                                             TransferCompletion)
from warehouse_orchestrator.monitors import SettleCheck
from warehouse_orchestrator.messages import Odom
from warehouse_orchestrator.policy import get_policy
from warehouse_orchestrator.testing import (first, line_doc, make_doc,
                                            make_engine, names)
from warehouse_scenarios import load_scenario, scenario_from_document
from warehouse_scenarios.generate import make_benchmark

SCENARIOS = os.path.join(os.path.dirname(__file__), "..", "..",
                         "warehouse_scenarios", "scenarios")


def t(event):
    return event["sim_ns"] / 1e9


def completed(engine):
    return [e["task_id"] for e in names(engine, "TASK_COMPLETED")]


# two sources feeding one pass-through dock with one staging bay ("w")
def dock_doc(n_robots=2, service_s=3.0, faults=(), window_s=240.0):
    sources = {"a": (0, 0), "b": (0, 4), "c": (0, 8)}
    nodes = {"j": (4, 4), "w": (8, 4), "d": (12, 4), "x": (16, 4, True),
             "y": (20, 4, True), "z": (24, 4, True)}
    edges = [("e_w", "j", "w"), ("e_d", "w", "d"), ("e_x", "d", "x"),
             ("e_y", "x", "y"), ("e_z", "y", "z")]
    stations = {"dock": ("d", service_s)}
    robots, items, tasks = {}, {}, []
    for i, (name, pos) in enumerate(list(sources.items())[:n_robots]):
        nodes[name] = pos
        edges.append(("e_" + name, name, "j"))
        stations["src_" + name] = (name, 1.0)
        robots["r%d" % (i + 1)] = name
        items["tote_" + name] = "src_" + name
        tasks.append({"id": "t_" + name, "item_id": "tote_" + name,
                      "source": "src_" + name, "destination": "dock"})
    return make_doc(nodes, edges, robots, stations, items, tasks, faults,
                    window_s=window_s)


# two docks facing each other across a narrow lane, optionally with a bay
def facing_doc(with_bay=True):
    nodes = {"sA": (0, 0), "n1": (4, 0), "n2": (8, 0), "sB": (12, 0)}
    edges = [("eA", "sA", "n1"), ("eM", "n1", "n2"), ("eB", "n2", "sB")]
    if with_bay:
        nodes["bay"] = (8, 3, True)
        edges.append(("eBay", "n2", "bay"))
    return make_doc(
        nodes, edges, robots={"r1": "sA", "r2": "sB"},
        stations={"A": ("sA", 1.0), "B": ("sB", 1.0)},
        inventory={"toteA": "A", "toteB": "B"},
        tasks=[{"id": "tA", "item_id": "toteA", "source": "A", "destination": "B"},
               {"id": "tB", "item_id": "toteB", "source": "B", "destination": "A"}])


# ------------------------------------------------------------------ T01
def test_t01_store_then_retrieve():
    scenario = load_scenario(os.path.join(SCENARIOS, "store_then_retrieve.json"))
    engine = HeadlessEngine(scenario, get_policy("baseline"), check_invariants=True)
    result = engine.run()
    t1_commit = first(engine, "DROPOFF_COMMITTED", task_id="t1")
    t2_start = first(engine, "PICKUP_STARTED", task_id="t2")
    assert t1_commit["seq"] < t2_start["seq"]
    assert first(engine, "TASK_ASSIGNED", task_id="t2")["seq"] > t1_commit["seq"]
    assert engine.orch.ledger.owner_of("t17") == "station:shipping"
    assert sorted(completed(engine)) == ["t1", "t2"]
    replan = first(engine, "ROUTE_REPLANNED")
    assert replan["previous"] == ["e2"] and replan["next"] == ["e3", "e4", "e5"]
    summary = summarize(result.events, result.manifest)
    assert summary["problems"] == []
    assert summary["completed"] == 2
    assert summary["throughput_per_sim_hour"] == pytest.approx(60.0)


# ------------------------------------------------------------------ T02
def test_t02_single_dock_contention_is_fifo_without_overlap():
    engine = make_engine(dock_doc(2))
    staged = False
    while engine.step():
        dock = engine.orch.stations["dock"]
        assert len(dock.active) <= 1
        if dock.active and engine.orch.robots["r2"].at_node == "w":
            staged = True
    assert staged, "second robot should stage in the bay while the dock is busy"
    assert sorted(completed(engine)) == ["t_a", "t_b"]
    order = [e["robot_id"] for e in names(engine, "STATION_ENQUEUED")
             if e["station_id"] == "dock"]
    served = [e["robot_id"] for e in names(engine, "DROPOFF_STARTED")]
    assert served == order[:len(served)]
    starts = names(engine, "DROPOFF_STARTED")
    commits = names(engine, "DROPOFF_COMMITTED")
    assert t(commits[0]) <= t(starts[1])


# ------------------------------------------------------------------ T03
def test_t03_full_staging_holds_upstream():
    engine = make_engine(dock_doc(3))
    upstream_hold = False
    while engine.step():
        dock = engine.orch.stations["dock"]
        assert len(dock.queue) + len(dock.permits) <= 3
        r3 = engine.orch.robots["r3"]
        # bay taken by r2: the third robot must wait at a real node upstream
        if engine.orch.robots["r2"].at_node == "w" and r3.wait_since is not None:
            assert r3.at_node in ("c", "j")
            upstream_hold = True
    assert upstream_hold
    assert sorted(completed(engine)) == ["t_a", "t_b", "t_c"]


# ------------------------------------------------------------------ T04
def test_t04_navigation_rejects_goal():
    engine = make_engine(line_doc(robot_at="j", faults=[
        {"kind": "nav_reject", "at_s": 0, "robot_id": "r1"}]))
    engine.run()
    failed = first(engine, "NAV_GOAL_FAILED")
    assert failed["status"] == "REJECTED"
    recovery = first(engine, "RECOVERY_STARTED")
    assert recovery["reason"] == "NAV_REJECTED" and recovery["attempt"] == 1
    arrival = first(engine, "STATION_ARRIVAL")
    assert first(engine, "PICKUP_STARTED")["seq"] > arrival["seq"] > failed["seq"]
    assert completed(engine) == ["t1"]


# ------------------------------------------------------------------ T05
def test_t05_abort_after_pickup_keeps_custody():
    engine = make_engine(line_doc(faults=[
        {"kind": "nav_abort", "at_s": 4.0, "robot_id": "r1"}]))
    engine.run_until(6.5)
    assert engine.orch.ledger.owner_of("tote1") == "robot:r1"
    recovery = first(engine, "RECOVERY_STARTED")
    assert recovery["reason"] == "NAV_ABORTED"
    assert recovery["checkpoint"] == "TO_DROPOFF"
    engine.run()
    assert completed(engine) == ["t1"]
    assert engine.orch.ledger.owner_of("tote1") == "station:storage"
    assert len(names(engine, "PICKUP_COMMITTED")) == 1


# ------------------------------------------------------------------ T06
def square_doc(faults=()):
    return make_doc(
        nodes={"j": (4, 0), "bay": (4, 3), "out": (8, 3), "rack": (8, 0)},
        edges=[("e2", "j", "rack"), ("e3", "j", "bay"), ("e4", "bay", "out"),
               ("e5", "out", "rack")],
        robots={"r1": "j"},
        stations={"north": ("bay", 1.0), "south": ("rack", 1.0)},
        inventory={"tote1": "north"},
        tasks=[{"id": "t1", "item_id": "tote1", "source": "north",
                "destination": "south"}],
        faults=faults)


def test_t06_block_before_entry_revokes_grant():
    # The robot must turn to face e3 first, so at 0.5 s it holds the grant
    # but has not crossed the entry boundary.
    engine = make_engine(square_doc([
        {"kind": "edge_block", "at_s": 0.5, "edge_id": "e3", "duration_s": 60}]))
    engine.run()
    assert first(engine, "GRANT_REVOKED", edge_id="e3")
    assert first(engine, "NAV_GOAL_FENCED")["reason"] == "GRANT_REVOKED"
    exits = [e["edge_id"] for e in names(engine, "EDGE_EXITED")]
    assert "e3" not in exits[:3] and exits[:3] == ["e2", "e5", "e4"]
    assert completed(engine) == ["t1"]


# ------------------------------------------------------------------ T07
def test_t07_block_with_robot_inside_keeps_occupancy():
    tasks = [{"id": "t1", "item_id": "tote1", "source": "receiving",
              "destination": "storage"},
             {"id": "t2", "item_id": "tote2", "source": "receiving",
              "destination": "storage", "release_s": 20}]
    engine = make_engine(line_doc(tasks, faults=[
        {"kind": "edge_block", "at_s": 4.0, "edge_id": "e1", "duration_s": 40}]))
    engine.run_until(4.3)
    assert engine.orch.traffic.holder_of("edge:e1") == "r1"  # still occupied
    engine.run()
    blocked, unblocked = first(engine, "EDGE_BLOCKED"), first(engine, "EDGE_UNBLOCKED")
    exit_e1 = first(engine, "EDGE_EXITED", edge_id="e1")
    assert blocked["seq"] < exit_e1["seq"] < unblocked["seq"]
    entries = [e for e in names(engine, "NAV_GOAL_STARTED") if e["edge_id"] == "e1"]
    assert not [e for e in entries if blocked["seq"] < e["seq"] < unblocked["seq"]]
    # t2 needs the closed lane, so it is not started until the lane reopens
    assert first(engine, "TASK_ASSIGNED", task_id="t2")["seq"] > unblocked["seq"]
    assert sorted(completed(engine)) == ["t1", "t2"]


# ------------------------------------------------------------------ T08
def test_t08_no_alternate_route_terminates_with_reason():
    engine = make_engine(line_doc(faults=[
        {"kind": "edge_block", "at_s": 3.0, "edge_id": "e2", "duration_s": 100}]),
        overrides={"no_route_timeout_s": 10.0})
    engine.run()
    failed = first(engine, "TASK_FAILED")
    assert failed["reason"] == "NO_ROUTE_TIMEOUT"
    assert 10.0 < t(failed) - t(first(engine, "ROUTE_UNAVAILABLE")) < 11.0
    # material is not lost: the robot still owns the tote and says so
    assert engine.orch.ledger.owner_of("tote1") == "robot:r1"
    assert first(engine, "RECONCILIATION_REQUIRED")["custody"] == "robot:r1"


# ------------------------------------------------------------------ T09
def test_t09_deadlock_with_retreat_bay_recovers():
    engine = make_engine(facing_doc(with_bay=True))
    engine.run()
    detected = first(engine, "DEADLOCK_DETECTED")
    assert sorted(detected["robots"]) == ["r1", "r2"]
    waits = [e for e in names(engine, "GRANT_WAIT_STARTED") if e["seq"] < detected["seq"]]
    assert t(detected) - max(t(e) for e in waits) >= 2.0  # persisted, not a blip
    recovery = first(engine, "DEADLOCK_RECOVERY_STARTED")
    assert recovery["bay"] == "bay" and recovery["yielding_robot"] == "r2"
    # the held node is released on telemetry, before the other robot is admitted
    cleared = first(engine, "NODE_CLEARED", robot_id="r2", node_id="n2")
    admitted = [e for e in names(engine, "NAV_GOAL_STARTED")
                if e["robot_id"] == "r1" and e["to_node"] == "n2"][0]
    assert recovery["seq"] < cleared["seq"] < admitted["seq"]
    assert first(engine, "DEADLOCK_RESOLVED")
    assert sorted(completed(engine)) == ["tA", "tB"]


# ------------------------------------------------------------------ T10
def test_t10_deadlock_without_bay_holds_and_reports():
    engine = make_engine(facing_doc(with_bay=False))
    engine.run()
    unresolved = first(engine, "DEADLOCK_UNRESOLVED")
    assert unresolved["reason"] == "NO_SAFE_RETREAT"
    assert unresolved["intervention_required"] is True
    assert not [e for e in names(engine, "NAV_GOAL_STARTED")
                if e["seq"] > unresolved["seq"]]
    assert completed(engine) == []
    orch = engine.orch
    assert orch.traffic.holder_of("node:n1") == "r1"
    assert orch.traffic.holder_of("node:n2") == "r2"
    assert orch.ledger.owner_of("toteA") == "robot:r1"


# ------------------------------------------------------------------ T11
def test_t11_heavy_queue_is_not_a_deadlock():
    engine = make_engine(dock_doc(3, service_s=10.0))
    engine.run()
    longest = max(e["waited_s"] for e in names(engine, "GRANT_WAIT_ENDED"))
    assert longest > 5.0
    assert not names(engine, "DEADLOCK_DETECTED")
    assert sorted(completed(engine)) == ["t_a", "t_b", "t_c"]


# ------------------------------------------------------------------ T12
def test_t12_replanning_is_bounded():
    scenario = scenario_from_document(make_benchmark(3, "saturated", window_s=600))
    policy = get_policy("variant")
    engine = HeadlessEngine(scenario, policy, check_invariants=True)
    engine.run()
    boundaries = ("TASK_ASSIGNED", "PICKUP_COMMITTED", "DESTINATION_DIVERTED",
                  "ROBOT_YIELDING", "DEADLOCK_RECOVERY_STARTED", "RETRY_STARTED")
    streak = {}
    switches = 0
    for e in engine.log.events:
        robot = e.get("robot_id") or e.get("yielding_robot")
        if e["event"] in boundaries:
            streak[robot] = 0
        elif e["event"] == "ROUTE_REPLANNED" and e["reason"] == "CONGESTION":
            switches += 1
            streak[robot] = streak.get(robot, 0) + 1
            assert streak[robot] <= policy.max_replans_per_leg
    assert switches > 0, "fixture should exercise congestion re-routing"


# ------------------------------------------------------------------ T13
def starvation_doc():
    tasks = [{"id": "old", "item_id": "tote_old", "source": "receiving",
              "destination": "storage", "priority": 0}]
    for i in range(30):
        tasks.append({"id": "hi%02d" % i, "item_id": "tote_hi%02d" % i,
                      "source": "receiving", "destination": "storage",
                      "priority": 3, "release_s": i * 10.0})
    return line_doc(tasks, window_s=300)


def test_t13_aging_serves_the_old_task():
    engine = make_engine(starvation_doc(), overrides={"aging_interval_s": 20.0})
    engine.run()
    done = first(engine, "TASK_COMPLETED", task_id="old")
    assert done is not None and done["cycle_s"] < 250.0
    # it overtook high-priority work that was already waiting
    assigned = first(engine, "TASK_ASSIGNED", task_id="old")
    released = {e["task_id"] for e in names(engine, "TASK_RELEASED")
                if e["seq"] < assigned["seq"]}
    taken = {e["task_id"] for e in names(engine, "TASK_ASSIGNED")
             if e["seq"] < assigned["seq"]}
    assert len(released - taken - {"old"}) > 0


def test_t13_without_aging_the_old_task_is_flagged():
    engine = make_engine(starvation_doc(),
                         overrides={"aging": False, "max_wait_flag_s": 60.0})
    engine.run()
    assert first(engine, "TASK_COMPLETED", task_id="old") is None
    flag = first(engine, "TASK_AGE_FLAGGED", task_id="old")
    assert flag is not None and flag["age_s"] > 60.0
    assert len(completed(engine)) > 5  # the system kept making progress


# ------------------------------------------------------------------ T14
@pytest.mark.parametrize("variant,reason", [
    ("wrong_station", "WRONG_STATION"), ("wrong_item", "WRONG_ITEM"),
    ("wrong_task", "UNKNOWN_TASK"), ("stale_generation", "STALE_GENERATION"),
    ("wrong_phase", "WRONG_PHASE"), ("wrong_slot", "SLOT_MISMATCH")])
def test_t14_invalid_station_update_is_rejected(variant, reason):
    engine = make_engine(line_doc(faults=[
        {"kind": "invalid_station_update", "at_s": 1.0, "variant": variant}]))
    engine.run_until(1.5)
    rejected = first(engine, "STATION_UPDATE_REJECTED")
    assert rejected["reason"] == reason
    assert rejected.get("custody") in ("station:receiving", None)
    assert rejected["transfer_id"] == "t1-pickup-1"  # attempted ids are logged
    orch = engine.orch
    assert orch.ledger.owner_of("tote1") == "station:receiving"
    assert len(orch.stations["receiving"].active) == 1
    assert not names(engine, "PICKUP_COMMITTED")
    engine.run()
    assert len(names(engine, "PICKUP_COMMITTED")) == 1
    assert completed(engine) == ["t1"]


def test_t14_update_with_no_active_transfer_is_rejected():
    engine = make_engine(line_doc())
    engine.run_until(5.0)
    engine.inject(TransferCompletion("k-unknown", "t1-pickup-9", "t1", "r1",
                                     "receiving", "tote1", "pickup", 9, 0))
    engine.run_until(5.5)
    assert first(engine, "STATION_UPDATE_REJECTED")["reason"] == "NO_ACTIVE_TRANSFER"
    assert engine.orch.ledger.owner_of("tote1") == "robot:r1"


# ------------------------------------------------------------------ T15
def test_t15_duplicate_commit_moves_custody_once():
    engine = make_engine(line_doc(faults=[
        {"kind": "ack_duplicate", "at_s": 0, "station_id": "receiving"}]))
    engine.run_until(3.0)
    assert len(names(engine, "PICKUP_COMMITTED")) == 1
    dup = names(engine, "DUPLICATE_TRANSFER_ACK")
    assert len(dup) == 1 and dup[0]["custody"] == "robot:r1"
    commit = first(engine, "PICKUP_COMMITTED")
    assert dup[0]["stored_commit_ns"] == commit["sim_ns"]
    # same key, different payload: flagged, nothing moves
    key = engine.orch.ledger.history[0].key
    engine.inject(TransferCompletion(key, "t1-pickup-1", "t1", "r1", "storage",
                                     "tote1", "pickup", 1, 0))
    engine.run_until(3.5)
    assert first(engine, "TRANSFER_CONFLICT")
    assert engine.orch.ledger.owner_of("tote1") == "robot:r1"
    engine.run()
    assert completed(engine) == ["t1"] and len(engine.orch.ledger.history) == 2


# ------------------------------------------------------------------ T16
def test_t16_lost_acknowledgment_is_reconciled_by_key():
    engine = make_engine(line_doc(faults=[
        {"kind": "ack_lost", "at_s": 0, "station_id": "receiving"}]))
    engine.run()
    reconciled = first(engine, "ACK_TIMEOUT_RECONCILED")
    commits = names(engine, "PICKUP_COMMITTED")
    assert reconciled and len(commits) == 1
    assert commits[0]["seq"] > reconciled["seq"]
    started = first(engine, "PICKUP_STARTED")
    assert t(commits[0]) - t(started) == pytest.approx(2.0 + 2.0, abs=0.11)
    assert completed(engine) == ["t1"]


# ------------------------------------------------------------------ T17
def test_t17_late_result_from_old_goal_is_ignored():
    engine = make_engine(line_doc(faults=[
        {"kind": "nav_abort", "at_s": 4.0, "robot_id": "r1"}]))
    engine.run_until(8.5)  # attempt 2 is under way on the same edge
    robot = engine.orch.robots["r1"]
    assert robot.goal is not None and robot.goal.generation == 2
    state_before = engine.orch.tasks["t1"].state
    exits_before = len(names(engine, "EDGE_EXITED"))
    engine.inject(NavResult("r1", "r1-g1", 1, SUCCEEDED, 1))
    engine.run_until(8.7)
    stale = first(engine, "STALE_RESULT_IGNORED")
    assert stale["goal_id"] == "r1-g1" and stale["active_goal"] == "r1-g2"
    assert engine.orch.tasks["t1"].state == state_before
    assert len(names(engine, "EDGE_EXITED")) == exits_before
    assert engine.orch.robots["r1"].goal.generation == 2
    engine.run()
    assert completed(engine) == ["t1"]


# ------------------------------------------------------------------ T18
def long_doc(faults):
    return make_doc(
        nodes={"in": (0, 0), "far": (30, 0)}, edges=[("e1", "in", "far")],
        robots={"r1": "in"},
        stations={"receiving": ("in", 1.0), "storage": ("far", 1.0)},
        inventory={"tote1": "receiving"},
        tasks=[{"id": "t1", "item_id": "tote1", "source": "receiving",
                "destination": "storage"}],
        faults=faults,
        robot_model={"max_speed_mps": 1.0, "accel_mps2": 0.5, "decel_mps2": 0.5,
                     "reaction_delay_s": 0.2})


def test_t18_stop_while_moving():
    engine = make_engine(long_doc([
        {"kind": "stop", "at_s": 8.0, "duration_s": 6.0, "reason": "TEST"}]))
    engine.run_until(8.0)
    assert engine.orch.robots["r1"].odom.v == pytest.approx(1.0)  # verified motion
    backend = engine.backend
    while engine.backend.now_ns < 13_900_000_000:
        engine.step()
        if engine.backend.now_ns > 8_400_000_000:
            assert backend.effective_command("r1")[1] == 0.0  # gate wins
    asserted = first(engine, "STOP_ASSERTED")
    confirmed = first(engine, "STOP_MOTION_CONFIRMED")
    assert confirmed["within_bound"] is True
    # d = v*t_r + v^2/(2a) = 0.2 + 1.0 = 1.2 m for this model
    assert confirmed["stop_distance_m"] == pytest.approx(1.2, abs=0.15)
    assert confirmed["stop_time_s"] == pytest.approx(2.2, abs=0.25)
    assert first(engine, "NAV_GOAL_FENCED")["reason"] == "STOP"
    assert not names(engine, "STOP_VIOLATION")
    engine.run()
    resumed = first(engine, "STOP_RESUMED")
    goals = names(engine, "NAV_GOAL_STARTED")
    assert not [g for g in goals if asserted["seq"] < g["seq"] < resumed["seq"]]
    after = [g for g in goals if g["seq"] > resumed["seq"]]
    assert after and after[0]["goal_gen"] == resumed["next_goal_gen"] == 2
    assert completed(engine) == ["t1"]


def test_t18_stop_scope_is_per_robot():
    doc = dock_doc(2, faults=[{"kind": "stop", "at_s": 2.5, "duration_s": 5.0,
                               "scope": "r2"}])
    engine = make_engine(doc)
    engine.run()
    assert first(engine, "STOP_ASSERTED")["robots"] == ["r2"]
    assert sorted(completed(engine)) == ["t_a", "t_b"]


# ------------------------------------------------------------------ T19
def test_t19_stop_just_before_commit_holds_the_transfer():
    engine = make_engine(line_doc(faults=[
        {"kind": "stop", "at_s": 1.0, "duration_s": 5.0}]))
    engine.run_until(5.5)
    assert first(engine, "TRANSFER_HELD_BY_STOP")
    assert engine.orch.ledger.owner_of("tote1") == "station:receiving"
    assert not names(engine, "PICKUP_COMMITTED")
    engine.run()
    order = [e["event"] for e in names(engine, "STOP_ASSERTED", "TRANSFER_HELD_BY_STOP",
                                       "STOP_RESUMED", "TRANSFER_RECONCILED_AFTER_STOP",
                                       "PICKUP_COMMITTED")]
    assert order == ["STOP_ASSERTED", "TRANSFER_HELD_BY_STOP", "STOP_RESUMED",
                     "TRANSFER_RECONCILED_AFTER_STOP", "PICKUP_COMMITTED"]
    assert completed(engine) == ["t1"]


def test_t19_stop_just_after_commit_records_which_won():
    engine = make_engine(line_doc(faults=[
        {"kind": "stop", "at_s": 2.4, "duration_s": 3.0}]))
    engine.run()
    commit, stop = first(engine, "PICKUP_COMMITTED"), first(engine, "STOP_ASSERTED")
    assert commit["seq"] < stop["seq"]
    assert not names(engine, "TRANSFER_HELD_BY_STOP")
    assert len(names(engine, "PICKUP_COMMITTED")) == 1
    assert completed(engine) == ["t1"]


# ------------------------------------------------------------------ T20
def test_t20_clear_without_resume_keeps_motion_inhibited():
    engine = make_engine(line_doc(faults=[
        {"kind": "stop", "at_s": 4.0, "duration_s": 2.0, "auto_resume": False},
        {"kind": "stale_nav_result", "at_s": 6.5, "robot_id": "r1"}]))
    engine.run_until(15.0)
    asserted, cleared = first(engine, "STOP_ASSERTED"), first(engine, "STOP_CLEARED")
    assert cleared and first(engine, "STALE_RESULT_IGNORED")
    assert not [g for g in names(engine, "NAV_GOAL_STARTED") if g["seq"] > asserted["seq"]]
    assert engine.orch.robots["r1"].odom.v == 0.0
    assert engine.orch.stop_state()["robots"]["r1"] == "CLEARED"
    assert not names(engine, "STOP_VIOLATION")
    engine.inject(StopResume("all"))
    engine.run()
    assert first(engine, "STOP_RESUMED")
    assert completed(engine) == ["t1"]


def test_t20_resume_is_rejected_while_the_cause_is_active():
    engine = make_engine(line_doc(faults=[
        {"kind": "stop", "at_s": 4.0, "duration_s": 50.0}]))
    engine.run_until(8.0)
    engine.inject(StopResume("all"))
    engine.run_until(9.0)
    assert first(engine, "STOP_RESUME_REJECTED")["reason"] == "STOP_REASON_ACTIVE"
    assert engine.orch.robots["r1"].stop == "LATCHED"


# ------------------------------------------------------------------ T21
def test_t21_missing_clock_ends_the_run_cleanly(tmp_path):
    engine = make_engine(line_doc(faults=[{"kind": "clock_stall", "at_s": 3.0}]),
                         wall_watchdog_s=0.05, out_dir=str(tmp_path))
    result = engine.run()
    assert result.valid is False and result.end_reason == "CLOCK_STALLED"
    assert engine.backend.now_ns == 3_000_000_000  # simulated durations froze
    ended = first(engine, "RUN_ENDED")
    assert ended["status"] == "INVALID_RUN"
    assert os.path.getsize(result.events_path) > 0  # diagnostics preserved
    assert result.manifest["valid"] is False


# ------------------------------------------------------------------ T22
def test_t22_prior_run_message_is_rejected_after_reset():
    doc = line_doc(faults=[{"kind": "prior_epoch_result", "at_s": 4.0, "robot_id": "r1"}])
    engine = make_engine(doc, run_epoch=2)
    assert engine.orch.ledger.owner_of("tote1") == "station:receiving"
    engine.run()
    rejected = first(engine, "EPOCH_REJECTED")
    assert rejected["message_epoch"] == 1 and rejected["run_epoch"] == 2
    exit_e1 = first(engine, "EDGE_EXITED", edge_id="e1")
    assert t(exit_e1) > 6.0  # the injected success did not end the leg early
    assert completed(engine) == ["t1"]


# ------------------------------------------------------------------ T23
def test_t23_stale_pose_cannot_authorise_a_transfer():
    # odometry disappears before the robot reaches the storage dock: the
    # orchestrator holds, and neither arrival nor transfer uses the stale pose
    engine = make_engine(line_doc(faults=[
        {"kind": "odom_dropout", "at_s": 11.0, "duration_s": 8.0, "robot_id": "r1"}]))
    engine.run()
    stale, fresh = first(engine, "ODOM_STALE"), first(engine, "ODOM_FRESH")
    arrival = first(engine, "STATION_ARRIVAL", station_id="storage")
    started = first(engine, "DROPOFF_STARTED")
    assert stale["seq"] < fresh["seq"] < arrival["seq"] < started["seq"]
    assert completed(engine) == ["t1"]


def test_t23_no_pose_means_no_admission():
    engine = make_engine(line_doc(faults=[
        {"kind": "odom_dropout", "at_s": 0.0, "duration_s": 3.0, "robot_id": "r1"}]))
    engine.run()
    denied = first(engine, "STATION_ADMISSION_DENIED", reason="STALE_POSE")
    started = first(engine, "PICKUP_STARTED")
    assert denied["seq"] < started["seq"] and started["sim_ns"] >= 3_000_000_000
    assert completed(engine) == ["t1"]


# ------------------------------------------------------------------ T24
class _NoOdomBackend(KinematicBackend):
    def ready(self):
        return False, "NO_MATCHING_PUBLISHER:/r1/odom"


def test_t24_readiness_check_refuses_to_start():
    scenario = scenario_from_document(line_doc())
    engine = HeadlessEngine(scenario, get_policy("baseline"),
                            backend=_NoOdomBackend(scenario))
    result = engine.run()
    assert result.valid is False
    assert result.end_reason == "NOT_READY:NO_MATCHING_PUBLISHER:/r1/odom"
    assert not names(engine, "TASK_RELEASED", "RUN_READY")


# ------------------------------------------------------------------ T27
def test_t27_no_transfer_until_pose_and_speed_settle():
    check = SettleCheck(0.10, 0.02, 0.05, 200_000_000)
    dock = (8.0, 0.0)

    def odom(ms, x, v=0.0, w=0.0):
        return Odom("r1", ms * 1_000_000, x, 0.0, 0.0, v, w)

    check.update(odom(0, 8.30, v=0.4), dock)      # overshot the dock, still moving
    assert not check.settled()
    check.update(odom(100, 8.05, v=0.2), dock)    # inside tolerance but moving
    assert not check.settled()
    check.update(odom(200, 8.02), dock)
    check.update(odom(300, 8.02), dock)
    assert not check.settled()                    # dwell not yet met
    check.update(odom(350, 8.02, w=0.2), dock)    # a wobble restarts the dwell
    check.update(odom(400, 8.02), dock)
    check.update(odom(500, 8.02), dock)
    assert not check.settled()
    check.update(odom(600, 8.02), dock)
    assert check.settled()

    engine = make_engine(line_doc(robot_at="j"))
    engine.run()
    arrival, started = first(engine, "STATION_ARRIVAL"), first(engine, "PICKUP_STARTED")
    assert t(started) - t(arrival) >= 0.2
    assert first(engine, "STATION_ADMISSION_DENIED", reason="NOT_SETTLED")


# ------------------------------------------------------------------ T28
def test_t28_paired_policies_share_the_workload(tmp_path):
    doc = make_benchmark(5, "saturated", window_s=300, warmup_s=30)
    summaries = {}
    for policy in ("baseline", "variant"):
        engine = HeadlessEngine(scenario_from_document(doc), get_policy(policy),
                                out_dir=str(tmp_path / policy), check_invariants=True)
        result = engine.run()
        assert result.valid
        summaries[policy] = summarize(result.events, result.manifest)
        assert summaries[policy]["problems"] == []
        assert summaries[policy]["completed"] > 0
    b, v = summaries["baseline"], summaries["variant"]
    assert b["workload_fingerprint"] == v["workload_fingerprint"]
    assert (b["window_start_ns"], b["window_end_ns"]) == \
        (v["window_start_ns"], v["window_end_ns"])
    report = compare([b], [v])
    assert report["combined"]["pairs"] == 1 and report["rejected_pairs"] == []


# ------------------------------------------------------------------ T29
@pytest.mark.parametrize("cancel_at", [2.4, 5.0])
def test_t29_cancel_while_loaded_keeps_the_tote_accounted_for(cancel_at):
    tasks = [{"id": "t1", "item_id": "tote1", "source": "receiving",
              "destination": "storage"},
             {"id": "t2", "item_id": "tote2", "source": "receiving",
              "destination": "storage", "release_s": 1.0}]
    engine = make_engine(line_doc(tasks, faults=[
        {"kind": "task_cancel", "at_s": cancel_at, "task_id": "t1"}]))
    engine.run()
    assert first(engine, "TASK_CANCELED", task_id="t1")
    item = first(engine, "RECONCILIATION_REQUIRED")
    assert item["item_id"] == "tote1" and item["custody"] == "robot:r1"
    assert engine.orch.ledger.owner_of("tote1") == "robot:r1"
    assert len([e for e in names(engine, "PICKUP_STARTED") if e["item_id"] == "tote1"]) == 1
    # a loaded robot is not handed new work
    assert first(engine, "TASK_ASSIGNED", task_id="t2") is None
    assert engine.manifest["reconciliation_items"][0]["item_id"] == "tote1"


def test_t29_cancel_during_transfer_is_refused():
    engine = make_engine(line_doc(faults=[
        {"kind": "task_cancel", "at_s": 1.0, "task_id": "t1"}]))
    engine.run()
    assert first(engine, "TASK_CANCEL_REJECTED")["reason"] == "TRANSFER_IN_PROGRESS"
    assert completed(engine) == ["t1"]


# ------------------------------------------------------------------ T30
def test_t30_simulator_speed_is_separate_from_simulated_throughput():
    rates, factors = [], []
    for dt in (0.1, 0.05):  # halving the step doubles the simulator's work
        doc = make_benchmark(2, "nominal", fleet=4, window_s=300, warmup_s=0)
        engine = HeadlessEngine(scenario_from_document(doc), get_policy("baseline"),
                                dt_s=dt)
        result = engine.run()
        summary = summarize(result.events, result.manifest)
        rates.append(summary["throughput_per_sim_hour"])
        factors.append(result.manifest["real_time_factor"])
    assert all(f > 1.0 for f in factors)
    # the KPI denominator is simulated time, so it barely moves with step size
    assert rates[1] == pytest.approx(rates[0], rel=0.15)


def test_fleet_sweep_runs_clean():
    for fleet in (1, 2, 4):
        doc = make_benchmark(4, "nominal", fleet=fleet, window_s=240, warmup_s=0)
        engine = HeadlessEngine(scenario_from_document(doc), get_policy("baseline"),
                                check_invariants=True)
        result = engine.run()
        assert result.valid and len(result.orchestrator.completed) > 0


def test_runs_are_reproducible():
    def run():
        doc = make_benchmark(7, "blocked", window_s=300, warmup_s=0)
        engine = HeadlessEngine(scenario_from_document(doc), get_policy("variant"))
        return engine.run().events
    assert run() == run()


# ------------------------------------------- physical obstacle vs logical closure
def test_physical_obstacle_is_discovered_by_stall_and_detoured():
    # No closure is announced: the robot meets the obstacle, stalls, the lane is
    # marked suspect, and the robot backs out and takes the other way round.
    doc = square_doc([{"kind": "edge_obstacle", "at_s": 0, "edge_id": "e3",
                       "duration_s": 100, "position": 0.6}])
    engine = make_engine(doc)
    engine.run()
    stall = first(engine, "NAV_STALL_DETECTED")
    blocked = first(engine, "EDGE_BLOCKED")
    assert stall["edge_id"] == "e3" and blocked["reason"] == "OBSTACLE_SUSPECTED"
    assert stall["seq"] < blocked["seq"]
    back = first(engine, "EDGE_EXITED", edge_id="e3")
    assert back["node_id"] == "j"  # reversed out of the lane
    assert first(engine, "EDGE_UNBLOCKED", reason="REPROBE")
    assert completed(engine) == ["t1"]


def test_offline_station_diverts_a_loaded_robot_to_an_eligible_dock():
    doc = make_doc(
        nodes={"in": (0, 0), "j": (4, 0), "d1": (8, 0), "d2": (4, 4)},
        edges=[("e1", "in", "j"), ("e2", "j", "d1"), ("e3", "j", "d2")],
        robots={"r1": "in"},
        stations={"src": ("in", 1.0), "dockA": ("d1", 1.0), "dockB": ("d2", 1.0)},
        inventory={"tote": "src"},
        tasks=[{"id": "t1", "item_id": "tote", "source": "src", "destination": "dockA",
                "destination_options": ["dockA", "dockB"]}],
        faults=[{"kind": "station_offline", "at_s": 3.0, "station_id": "dockA",
                 "duration_s": 100}])
    engine = make_engine(doc)
    engine.run()
    diverted = first(engine, "DESTINATION_DIVERTED")
    assert diverted["previous"] == "dockA" and diverted["station_id"] == "dockB"
    assert engine.orch.ledger.owner_of("tote") == "station:dockB"
    assert completed(engine) == ["t1"]


def test_offline_station_without_alternative_holds_custody_until_it_returns():
    engine = make_engine(line_doc(faults=[
        {"kind": "station_offline", "at_s": 3.0, "station_id": "storage",
         "duration_s": 30}]))
    engine.run_until(30.0)
    assert engine.orch.ledger.owner_of("tote1") == "robot:r1"
    assert not names(engine, "DROPOFF_STARTED")
    engine.run()
    online = first(engine, "STATION_ONLINE")
    assert first(engine, "DROPOFF_STARTED")["seq"] > online["seq"]
    assert completed(engine) == ["t1"]
