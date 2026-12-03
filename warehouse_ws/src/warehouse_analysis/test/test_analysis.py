"""Analyzer checks on hand-crafted event fixtures (case T25) and real runs."""
import pytest

from warehouse_analysis import (check_events, compare, percentile,
                                relative_improvement, summarize, task_rows)

S = 1_000_000_000
HAPPY = ["RELEASED", "ASSIGNED", "TO_PICKUP", "PICKUP_QUEUE", "PICKING", "CARRYING",
         "TO_DROPOFF", "DROPOFF_QUEUE", "DROPPING", "COMPLETED"]


class Log:
    def __init__(self):
        self.events = []

    def add(self, ns, event, **fields):
        record = {"schema_version": 1, "run_id": "fixture", "seq": len(self.events) + 1,
                  "sim_ns": ns, "event": event}
        record.update(fields)
        self.events.append(record)
        return record

    def task(self, task_id, release_ns, complete_ns, step_ns=1):
        """A legal lifecycle whose completion lands exactly on complete_ns."""
        self.add(release_ns, "TASK_RELEASED", task_id=task_id, kind="move")
        prev = None
        for index, state in enumerate(HAPPY):
            ns = complete_ns if state == "COMPLETED" else release_ns + index * step_ns
            if state == "COMPLETED":
                self.add(ns, "DROPOFF_COMMITTED", task_id=task_id,
                         transfer_id=task_id + "-drop-1", station_id="s", robot_id="r1")
            self.add(ns, "TASK_STATE", task_id=task_id, prev=prev, state=state)
            if state == "ASSIGNED":
                self.add(ns, "TASK_ASSIGNED", task_id=task_id, robot_id="r1")
            prev = state
        return self.add(complete_ns, "TASK_COMPLETED", task_id=task_id, station_id="s")

    def sorted(self):
        self.events.sort(key=lambda e: e["sim_ns"])
        for i, e in enumerate(self.events, 1):
            e["seq"] = i
        return self.events


# ------------------------------------------------------------------ T25
def test_t25_window_is_half_open_and_duplicates_count_once():
    t0, t1 = 100 * S, 200 * S
    log = Log()
    log.task("at_t0", 50 * S, t0)            # counted: t0 is inside [t0, t1)
    log.task("just_inside", 60 * S, t1 - 1)  # counted
    log.task("at_t1", 70 * S, t1)            # excluded
    log.task("before", 10 * S, t0 - 1)       # excluded
    events = log.sorted()
    duplicate = dict(next(e for e in events if e["event"] == "TASK_COMPLETED"
                          and e["task_id"] == "just_inside"))
    events.append(duplicate)
    duplicate["seq"] = len(events)
    duplicate["sim_ns"] = events[-2]["sim_ns"]
    summary = summarize(events, window=(t0, t1))
    assert summary["completed"] == 2
    assert summary["throughput_per_sim_hour"] == pytest.approx(3600 * 2 / 100)
    assert any("duplicate completion" in p for p in summary["problems"])
    assert summary["valid"] is False  # a flagged log is not silently trusted


def test_unfinished_work_is_reported_not_dropped():
    log = Log()
    log.task("done", 10 * S, 50 * S)
    log.add(20 * S, "TASK_RELEASED", task_id="open", kind="move")
    log.add(20 * S, "TASK_STATE", task_id="open", prev=None, state="RELEASED")
    summary = summarize(log.sorted(), window=(0, 100 * S))
    assert summary["released_in_cohort"] == 2
    assert summary["unfinished_in_cohort"] == 1
    assert summary["completion_fraction"] == 0.5
    assert summary["max_open_task_age_s"] == 80.0
    # WIP integrates released-but-unfinished work: 40 s + 80 s over 100 s
    assert summary["time_weighted_wip"] == pytest.approx(1.2)


def test_buckets_are_exclusive_and_sum_to_cycle_time():
    log = Log()
    log.task("t", 0, 90 * S, step_ns=10 * S)
    row = task_rows(log.sorted())["t"]
    assert row["cycle_s"] == 90.0 and row["execution_s"] == 80.0
    buckets = ("dispatch_wait_s", "travel_to_pickup_s", "pickup_queue_s",
               "pickup_service_s", "loaded_travel_s", "drop_queue_s",
               "drop_service_s", "recovery_s", "traffic_wait_s", "station_wait_s")
    assert sum(row[b] for b in buckets) == pytest.approx(row["cycle_s"])
    assert row["dispatch_wait_s"] == 20.0 and row["drop_service_s"] == 10.0


def test_integrity_checks_catch_a_broken_log():
    log = Log()
    log.task("t", 0, 9)
    events = log.sorted()
    assert check_events(events) == []
    gap = [dict(e) for e in events]
    gap[3]["seq"] = 99
    assert any("sequence gap" in p for p in check_events(gap))
    back = [dict(e) for e in events]
    back[5]["sim_ns"] = -1
    assert any("backwards" in p for p in check_events(back))
    illegal = [dict(e) for e in events if not
               (e["event"] == "TASK_STATE" and e["state"] == "PICKING")]
    for i, e in enumerate(illegal, 1):
        e["seq"] = i
    assert any("illegal transition" in p for p in check_events(illegal))
    mixed = [dict(e) for e in events]
    mixed[-1]["run_id"] = "another_run"
    assert any("cross run identities" in p for p in check_events(mixed))
    assert check_events([]) == ["log is empty"]


def test_completion_without_destination_commit_is_flagged():
    log = Log()
    log.task("t", 0, 9)
    events = [e for e in log.sorted() if e["event"] != "DROPOFF_COMMITTED"]
    for i, e in enumerate(events, 1):
        e["seq"] = i
    assert any("0 destination commits" in p for p in check_events(events))


# ----------------------------------------------------- the improvement maths
def test_relative_improvement_worked_example():
    assert relative_improvement(100, 121) == pytest.approx(21.0)
    assert relative_improvement(0, 5) is None  # undefined for a zero baseline
    # a 21% throughput gain is not a 21% cycle-time cut
    assert 100 * (1 - 1 / 1.21) == pytest.approx(17.36, abs=0.01)


def test_percentile_method():
    assert percentile([1, 2, 3, 4], 0.5) == 2.5
    assert percentile([10], 0.95) == 10
    assert percentile([], 0.5) is None


def _row(scenario, seed, completed, fingerprint="f", valid=True, window_s=3600):
    return {"scenario_id": scenario, "seed": seed, "policy_id": "p", "valid": valid,
            "workload_fingerprint": fingerprint, "window_start_ns": 0,
            "window_end_ns": window_s * S, "completed": completed,
            "throughput_per_sim_hour": 3600.0 * completed / window_s,
            "median_cycle_s": 30.0, "p95_cycle_s": 60.0, "completion_fraction": 1.0,
            "failure_counts": {}, "deadlocks_detected": 0, "unfinished_in_cohort": 0,
            "max_open_task_age_s": 0.0}


def test_paired_comparison_uses_ratio_of_pooled_rates():
    base = [_row("s", 1, 100), _row("s", 2, 50)]
    var = [_row("s", 1, 121), _row("s", 2, 62)]
    block = compare(base, var, n_boot=200)["combined"]
    assert block["pairs"] == 2
    assert block["baseline_rate_per_sim_hour"] == 75.0
    assert block["relative_improvement_pct"] == pytest.approx(100 * (183 - 150) / 150, abs=0.01)
    assert block["mean_per_pair_pct"] == pytest.approx((21.0 + 24.0) / 2)
    low, high = block["ci95_relative_pct"]
    assert low <= block["relative_improvement_pct"] <= high
    assert block["pairs_improved"] == 2


def test_mismatched_or_invalid_pairs_are_rejected_and_counted():
    base = [_row("s", 1, 100), _row("s", 2, 100), _row("s", 3, 100), _row("s", 4, 100),
            _row("s", 5, 100)]
    var = [_row("s", 1, 120), _row("s", 2, 120, fingerprint="other"),
           _row("s", 3, 120, valid=False), _row("s", 4, 120, window_s=1800)]
    report = compare(base, var, n_boot=50)
    assert report["combined"]["pairs"] == 1
    assert sorted(r["reason"] for r in report["rejected_pairs"]) == [
        "INVALID_RUN", "UNPAIRED", "WINDOW_MISMATCH", "WORKLOAD_MISMATCH"]


def test_zero_baseline_reports_absolute_change_only():
    block = compare([_row("s", 1, 0)], [_row("s", 1, 5)])["combined"]
    assert block["relative_improvement_pct"] is None
    assert block["absolute_change_per_sim_hour"] == 5.0
