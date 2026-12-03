"""Pure unit tests: no engine loop, small fixtures, millisecond runtime."""
import math

import pytest

from warehouse_orchestrator import task_fsm as fsm
from warehouse_orchestrator.deadlock import find_cycles
from warehouse_orchestrator.kinematic_backend import KinematicBackend
from warehouse_orchestrator.ledger import Ledger, transfer_key
from warehouse_orchestrator.messages import NavResult, Odom
from warehouse_orchestrator.monitors import StopMonitor
from warehouse_orchestrator.planner import Planner
from warehouse_orchestrator.policy import get_policy
from warehouse_orchestrator.testing import line_doc, make_doc
from warehouse_orchestrator.traffic import Traffic
from warehouse_scenarios import scenario_from_document
from warehouse_scenarios.generate import make_benchmark


# ------------------------------------------------------------- state machine
def test_happy_path_is_legal():
    path = [fsm.RELEASED, fsm.ASSIGNED, fsm.TO_PICKUP, fsm.PICKUP_QUEUE, fsm.PICKING,
            fsm.CARRYING, fsm.TO_DROPOFF, fsm.DROPOFF_QUEUE, fsm.DROPPING, fsm.COMPLETED]
    for current, new in zip(path, path[1:]):
        assert fsm.transition(current, new) == new


@pytest.mark.parametrize("current,new", [
    (fsm.RELEASED, fsm.PICKING), (fsm.PICKUP_QUEUE, fsm.CARRYING),
    (fsm.TO_DROPOFF, fsm.COMPLETED), (fsm.COMPLETED, fsm.RELEASED),
    (fsm.FAILED, fsm.ASSIGNED), (fsm.PICKING, fsm.CANCELED)])
def test_illegal_transitions_raise(current, new):
    with pytest.raises(fsm.IllegalTransition):
        fsm.transition(current, new)


def test_recovery_returns_only_to_a_travel_checkpoint():
    assert fsm.is_legal(fsm.RECOVERING, fsm.TO_DROPOFF)
    assert not fsm.is_legal(fsm.RECOVERING, fsm.DROPPING)
    assert all(not fsm.LEGAL[s] for s in fsm.TERMINAL)


# -------------------------------------------------------------------- ledger
def test_ledger_commit_is_idempotent():
    ledger = Ledger({"tote": "A"})
    key = transfer_key("run", "t1", "pickup", 1)
    first = ledger.commit(key, "x1", "tote", "station:A", "robot:r1", 5)
    assert first.status == "COMMITTED" and ledger.owner_of("tote") == "robot:r1"
    again = ledger.commit(key, "x1", "tote", "station:A", "robot:r1", 9)
    assert again.status == "DUPLICATE" and again.record.commit_ns == 5
    conflict = ledger.commit(key, "x1", "tote", "station:B", "robot:r1", 9)
    assert conflict.status == "CONFLICT"
    assert len(ledger.history) == 1 and ledger.owner_of("tote") == "robot:r1"


def test_ledger_rejects_a_transfer_from_the_wrong_owner():
    ledger = Ledger({"tote": "A"})
    result = ledger.commit("k", "x", "tote", "station:B", "robot:r1", 1)
    assert result.status == "REJECTED" and result.reason == "CUSTODY_MISMATCH"
    assert ledger.owner_of("tote") == "station:A"


def test_reservation_is_not_custody():
    ledger = Ledger({"tote": "A"})
    assert ledger.reserve("tote", "t1") and not ledger.reserve("tote", "t2")
    assert ledger.owner_of("tote") == "station:A"
    ledger.unreserve("tote", "t1")
    assert ledger.reserve("tote", "t2")


# ------------------------------------------------------------------- traffic
def test_grants_are_all_or_nothing():
    traffic = Traffic()
    assert traffic.acquire("r1", ["edge:e", "node:n"])
    assert not traffic.acquire("r2", ["edge:f", "node:n"])
    assert traffic.holder_of("edge:f") is None  # nothing was taken
    assert traffic.acquire("r1", ["edge:e", "node:n"])  # re-entrant
    assert not traffic.release("r2", "node:n")
    assert traffic.release("r1", "node:n") and traffic.acquire("r2", ["node:n"])


def test_closures_bump_the_revision_once():
    traffic = Traffic()
    assert traffic.block("e", "X") and not traffic.block("e", "Y")
    assert traffic.closure_rev == 1 and traffic.blocked["e"] == "X"
    assert traffic.unblock("e") and not traffic.unblock("e")
    assert traffic.closure_rev == 2


# ------------------------------------------------------------------- planner
def square():
    return scenario_from_document(make_doc(
        nodes={"a": (0, 0), "b": (4, 0), "c": (4, 3), "d": (0, 3)},
        edges=[("ab", "a", "b"), ("bc", "b", "c"), ("cd", "c", "d"), ("da", "d", "a")],
        robots={"r1": "a"}, stations={"S": ("a", 1.0), "T": ("c", 1.0)},
        inventory={"i": "S"},
        tasks=[{"id": "t", "item_id": "i", "source": "S", "destination": "T"}]))


def test_shortest_route_and_blocked_edge():
    planner = Planner(square())
    cost, route = planner.route("a", "b")
    assert route == [("ab", "b")] and cost == pytest.approx(4.0 + 1.0)
    _, detour = planner.route("a", "b", blocked={"ab"})
    assert detour == [("da", "d"), ("cd", "c"), ("bc", "b")]
    assert planner.route("a", "b", blocked={"ab", "da"}) is None
    assert planner.route("a", "a") == (0.0, [])


def test_extra_cost_changes_the_choice():
    planner = Planner(square())
    _, route = planner.route("a", "c")
    assert route == [("da", "d"), ("cd", "c")]  # equal cost: stable tie-break
    assert planner.route("a", "c")[1] == route
    _, avoided = planner.route("a", "c", extra=lambda e, n: 10.0 if n == "d" else 0.0)
    assert avoided == [("ab", "b"), ("bc", "c")]


def test_astar_matches_dijkstra_on_the_benchmark_graph():
    scenario = scenario_from_document(make_benchmark(1, "nominal", window_s=60))
    planner = Planner(scenario)
    nodes = sorted(scenario.nodes)
    for start in nodes[::3]:
        for goal in nodes[::4]:
            plain = planner.route(start, goal, blocked={"ea2"})
            guided = planner.route(start, goal, blocked={"ea2"}, heuristic=True)
            assert (plain is None) == (guided is None)
            if plain:
                assert guided[0] == pytest.approx(plain[0])
                assert planner.travel_time(start, goal, {"ea2"}, 1) == pytest.approx(plain[0])


def test_directed_edge_is_one_way_for_planning():
    scenario = scenario_from_document(make_doc(
        nodes={"a": (0, 0), "b": (4, 0), "c": (4, 3)},
        edges=[("ab", "a", "b", True), ("bc", "b", "c"), ("ca", "c", "a")],
        robots={"r1": "a"}, stations={"S": ("a", 1.0), "T": ("b", 1.0)},
        inventory={"i": "S"},
        tasks=[{"id": "t", "item_id": "i", "source": "S", "destination": "T"}]))
    planner = Planner(scenario)
    assert planner.route("a", "b")[1] == [("ab", "b")]
    assert planner.route("b", "a")[1] == [("bc", "c"), ("ca", "a")]


# ------------------------------------------------------------------ deadlock
def test_cycle_detection():
    assert find_cycles({"a": {"b"}, "b": {"a"}}) == [["a", "b"]]
    assert find_cycles({"a": {"b"}, "b": {"c"}}) == []           # a chain is a queue
    assert find_cycles({"a": {"b"}, "b": {"c"}, "c": {"a"}, "d": {"a"}}) == [["a", "b", "c"]]
    assert find_cycles({"a": {"b"}, "b": {"a"}, "x": {"y"}, "y": {"x"}}) == \
        [["a", "b"], ["x", "y"]]
    assert find_cycles({}) == []


# -------------------------------------------------------------------- policy
def test_retry_delays():
    backoff = get_policy("retry_only")
    assert [backoff.retry_delay_s(k) for k in (1, 2, 3, 4, 5)] == [1.0, 2.0, 4.0, 8.0, 8.0]
    assert [get_policy("baseline").retry_delay_s(k) for k in (1, 2)] == [2.0, 2.0]
    with pytest.raises(ValueError):
        get_policy("nope")


# ---------------------------------------------------------------- kinematics
def drive(backend, robot_id="r1", limit_s=60.0):
    results = []
    while backend.now_ns < limit_s * 1e9:
        results += [o for o in backend.step() if isinstance(o, NavResult)]
        if results:
            break
    return results


def test_trapezoid_profile_reaches_the_node_and_respects_limits():
    scenario = scenario_from_document(line_doc())
    backend = KinematicBackend(scenario)
    backend.send_goal("r1", "g1", 1, "e1", "j")
    peak = 0.0
    result = None
    while result is None:
        for obs in backend.step():
            if isinstance(obs, Odom):
                peak = max(peak, obs.v)
            elif isinstance(obs, NavResult):
                result = obs
    assert result.status == "SUCCEEDED"
    robot = backend.robots["r1"]
    assert (robot.node, robot.x, robot.v) == ("j", 4.0, 0.0)
    assert peak == pytest.approx(1.0)
    # 4 m at 1 m/s with 1 m/s^2 ramps: 1 + 3 + 1 = 5 s in the ideal profile
    assert backend.now_ns / 1e9 == pytest.approx(5.0, abs=0.3)


def test_bad_goals_are_rejected():
    backend = KinematicBackend(scenario_from_document(line_doc()))
    backend.send_goal("r1", "g1", 1, "e2", "rack")  # not adjacent
    assert drive(backend)[0].reason == "BAD_GOAL"
    backend.send_goal("r1", "g2", 2, "nope", "j")
    assert drive(backend)[0].status == "REJECTED"


def test_obstacle_holds_the_robot_short_of_it():
    backend = KinematicBackend(scenario_from_document(line_doc()))
    backend.place_obstacle("o", "e1", 0.5)
    backend.send_goal("r1", "g1", 1, "e1", "j")
    for _ in range(100):
        backend.step()
    robot = backend.robots["r1"]
    assert robot.v == 0.0 and robot.x == pytest.approx(2.0 - 0.5, abs=0.05)
    backend.remove_obstacle("o")
    assert drive(backend)[0].status == "SUCCEEDED"


def test_gate_overrides_an_active_goal_and_releases_it():
    backend = KinematicBackend(scenario_from_document(line_doc()))
    backend.send_goal("r1", "g1", 1, "e1", "j")
    for _ in range(20):
        backend.step()
    backend.set_stop("r1", True)
    for _ in range(30):
        backend.step()
    requested, effective = backend.effective_command("r1")
    assert requested > 0 and effective == 0.0 and backend.robots["r1"].v == 0.0
    assert backend.robots["r1"].goal is not None  # controller still wants to move
    backend.set_stop("r1", False)
    assert drive(backend)[0].status == "SUCCEEDED"


def test_wheel_speed_inversion_from_the_reference():
    r, b, v, w = 0.10, 0.50, 0.60, 0.40
    right, left = (v + b * w / 2) / r, (v - b * w / 2) / r
    assert (right, left) == pytest.approx((7.0, 5.0))
    assert r * (right + left) / 2 == pytest.approx(v)
    assert r * (right - left) / b == pytest.approx(w)


def test_stop_monitor_reports_time_distance_and_violations():
    def odom(ms, x, v):
        return Odom("r1", ms * 1_000_000, x, 0.0, 0.0, v, 0.0)

    monitor = StopMonitor(0, odom(0, 0.0, 1.0), 0.02, 0.05, 200_000_000, 2_500_000_000)
    assert monitor.update(odom(500, 0.4, 0.5)) is None
    assert monitor.update(odom(1000, 0.6, 0.0)) is None
    report = monitor.update(odom(1200, 0.6, 0.0))
    assert report["event"] == "STOP_MOTION_CONFIRMED"
    assert (report["stop_time_s"], report["stop_distance_m"]) == (1.0, 0.6)
    moved = monitor.update(odom(1500, 0.7, 0.3))
    assert moved["reason"] == "MOTION_WHILE_LATCHED"

    late = StopMonitor(0, odom(0, 0.0, 1.0), 0.02, 0.05, 200_000_000, 2_500_000_000)
    assert late.update(odom(2600, 2.6, 1.0))["reason"] == "NOT_STOPPED_WITHIN_BOUND"


def test_ideal_stopping_distance_formula():
    v, t_r, a = 1.0, 0.20, 0.50
    assert v * t_r + v * v / (2 * a) == pytest.approx(1.20)
    assert math.isclose(300, 3600 / 12)  # one dock, 12 s service: 300 visits/h bound


def test_replay_recording_matches_the_run(tmp_path):
    import os
    from warehouse_scenarios import load_scenario
    from warehouse_orchestrator.policy import get_policy
    from warehouse_orchestrator.viewer import write_replay

    here = os.path.dirname(os.path.abspath(__file__))
    scenario = load_scenario(os.path.join(
        here, "..", "..", "warehouse_scenarios", "scenarios", "store_then_retrieve.json"))
    path = str(tmp_path / "replay.html")
    data = write_replay(scenario, get_policy("baseline"), path)
    assert data["valid"] and data["summary"]["completed"] == 2
    assert data["frames"][-1][3][0] == 2                     # completed counter
    assert any(frame[2] and "e2" in frame[2][0] for frame in data["frames"])  # blocked edge shown
    assert any("replanned" in event[2] for event in data["events"])
    page = open(path, encoding="utf-8").read()
    assert "__REPLAY_DATA__" not in page and '"run_id"' in page
