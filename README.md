# AMR/ASRS Validation Simulator

A warehouse simulator for testing how a small fleet of mobile robots moves
totes between receiving, storage and shipping stations: navigation over a
route graph, station queues, blocked paths, retries, deadlocks, invalid
station messages and a simulated stop. Every run writes a structured event log
from which cycle time and throughput are computed.

Python · ROS 2 (Jazzy) · Gazebo (Harmonic) · C++17 · JSON

## What has been run, and what has not

This repository was written on a machine with Python and a C++ compiler but
**no ROS 2, Gazebo or colcon**. That splits the code in two:

| Part | Status |
|---|---|
| Scenario schema, validation, generators (`warehouse_scenarios`) | Run and tested here |
| Orchestrator, traffic, stations, recovery, stop protocol, headless engine (`warehouse_orchestrator`) | Run and tested here: 111 Python tests pass |
| Event-log checks, metrics, paired comparison (`warehouse_analysis`) | Run and tested here |
| Benchmark sweep (`benchmarks/run_benchmark.py`) | Run here: 600 runs, 0 invalid |
| C++ command gate and waypoint follower (header-only core of `warehouse_robot`) | Built and tested here standalone: 10 tests pass |
| C++ `robot_adapter_node` (rclcpp action server) | Written against Jazzy APIs, **never compiled** |
| `ros_backend.py`, `ros_node.py`, launch file, interface package | Written, **never executed** |
| Gazebo robot model, generated worlds, bridge configs | XML is well-formed and worlds agree with their scenarios; **never loaded in Gazebo** |

So the tested results below come from the headless kinematic backend, which
stands in for Gazebo and the C++ adapter with a fixed 0.1 s step. Expect to
debug the ROS/Gazebo layer on first build.

## Quick start (no ROS needed)

Requires Python 3.8+ and nothing outside the standard library (pytest for tests).

```bash
python sim.py validate warehouse_ws/src/warehouse_scenarios/scenarios/store_then_retrieve.json
python sim.py run      warehouse_ws/src/warehouse_scenarios/scenarios/store_then_retrieve.json --policy baseline --out runs
python sim.py analyze  runs/store_then_retrieve_seed17_baseline.events.jsonl
python sim.py view     warehouse_ws/src/warehouse_scenarios/scenarios/blocked_recovery.json --policy variant
python sim.py generate --profile saturated --seed 3 -o my_scenario.json
python sim.py compare  results/archive/baseline results/archive/variant

python -m pytest                      # 111 tests, about a second
python benchmarks/run_benchmark.py    # full sweep, about 30 s on 8 cores
```

### Watching a run

`sim.py view` runs a scenario and opens an animated replay in the browser: the
route graph, robots coloured by state, totes, station queues, blocked paths and
a clickable event feed, with play, speed and seek controls. The page is a single
HTML file with its data embedded (written to `runs/`), so it needs no server.
It replays the headless kinematic run; it is not Gazebo.

C++ core tests without ROS:

```bash
cd warehouse_ws/src/warehouse_robot
cmake -S . -B build -DWAREHOUSE_STANDALONE=ON && cmake --build build && ./build/test_core
```

> **Path caveat.** `make` cannot handle a `:` in a directory name. If this
> project sits in a folder such as `AMR:ASRS Validation Simulator`, copy
> `warehouse_ws` somewhere without a colon (for example `~/warehouse_ws`)
> before running CMake or colcon. The Python commands work in place.

## With ROS 2 and Gazebo (unverified)

```bash
cd ~/warehouse_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch warehouse_bringup warehouse_sim.launch.py scenario:=store_then_retrieve policy:=variant headless:=true
```

Worlds and bridge configs are generated from scenarios so they cannot drift:

```bash
python warehouse_ws/src/warehouse_gazebo/scripts/generate_world.py \
    <scenario.json> --world <name>.sdf --bridge <name>_bridge.yaml
```

Runtime interfaces:

| Name | Type | Purpose |
|---|---|---|
| `/<robot>/navigate_edge` | action `NavigateEdge` | Drive one graph edge; result echoes goal id, generation and run epoch |
| `/<robot>/odom`, `/<robot>/cmd_vel` | topics | Bridged to Gazebo; the adapter is the only `cmd_vel` publisher |
| `/warehouse/stop_state` | `StopState`, reliable + transient local | Latched, cleared-pending-resume, clear |
| `/warehouse/task_events` | `TaskEvent`, reliable | Mirror of the JSON Lines event log |
| `/warehouse/query_station` | service | Read-only station snapshot |
| `/warehouse/stop_command` | service | Assert, clear or resume a stop |

## Layout

```
sim.py                      launcher for the CLI, no install needed
benchmarks/run_benchmark.py paired policy sweep
results/                    output of the last sweep (report, raw runs, seed-1 logs)
warehouse_ws/src/
  warehouse_scenarios/      JSON model, strict validation, schedule, generators, schema
  warehouse_orchestrator/   task FSM, ledger, traffic, planner, stations, recovery,
                            deadlock detection, stop protocol, engine, CLI, replay viewer, ROS node
  warehouse_analysis/       log checker, cycle-time metrics, paired comparison
  warehouse_interfaces/     msg / srv / action definitions
  warehouse_robot/          C++ command gate, waypoint follower, adapter node
  warehouse_description/    Gazebo diff-drive robot model
  warehouse_gazebo/         world generator, generated worlds and bridge configs
  warehouse_bringup/        launch file
```

## How it works

- **One transition owner.** Callbacks and the schedule only queue immutable
  messages; the orchestrator applies them one at a time and is the only writer
  of task state, custody and traffic grants.
- **Time** is integer nanoseconds of simulated time. Wall time is used only to
  notice that the simulated clock has stopped.
- **Traffic.** Each edge and node holds one robot. A robot is granted an edge
  and its exit node together, and frees the node behind it only once odometry
  shows its footprint has cleared.
- **Stations.** FIFO approach permits, a fixed number of service slots, and a
  completion message that must match station, item, task, phase, generation and
  slot. Custody moves once per idempotency key (`run|task|phase|generation`),
  so duplicate or lost acknowledgments cannot move a tote twice or lose it.
- **Recovery.** A failed goal is fenced and cancelled, then retried a bounded
  number of times (fixed delay or capped backoff). There is a stall watchdog, a
  no-route wait with timeout, and a deadline from assignment. Every terminal
  failure carries a reason.
- **Deadlock.** A wait-for graph is checked for cycles that persist 2 s; one
  robot retreats to a free non-dock node, otherwise the run reports
  `DEADLOCK_UNRESOLVED`.
- **Stop.** Latched → cleared (motion still inhibited) → explicit resume. A
  stop wins over navigation at the command gate; transfers that complete during
  a stop are held and reconciled on resume.

Policies are presets in `policy.py`: `baseline` (nearest robot, shortest path,
fixed retry), `route_only`, `station_only`, `retry_only`, and `variant`
(station-aware assignment + congestion-aware routing + backoff).

## Validation matrix

`warehouse_orchestrator/test/test_matrix.py` holds one or more tests per row;
T25 is in `warehouse_analysis/test`, T26 in `warehouse_scenarios/test`.

| IDs | Area |
|---|---|
| T01–T03 | Store/retrieve flow, single-dock FIFO, full staging holds upstream |
| T04–T08 | Goal rejection, abort while loaded, blocks before and inside an edge, no route |
| T09–T13 | Deadlock with and without a retreat bay, queue is not a deadlock, bounded replanning, aging |
| T14–T17 | Invalid station updates, duplicate commit, lost acknowledgment, late result from an old goal |
| T18–T20 | Stop while moving, stop around a transfer commit, clear without resume |
| T21–T24 | Missing clock, prior-run message, stale or absent pose, readiness check |
| T25–T26 | Half-open measurement window, scenario rejection with paths |
| T27–T30 | Settle before transfer, paired workloads, cancel while loaded, sim speed vs sim throughput |

## Benchmark

Full table: [`results/BENCHMARK.md`](results/BENCHMARK.md). Protocol: 6 load
profiles × 20 seeds × 5 policies, 4 robots, a 1800 s window after 120 s of
warm-up. Each baseline/variant pair replays the same pre-generated releases and
faults. The metric is unique completed tasks per simulated hour on `[t0, t1)`.

| Profile | Baseline /h | Variant /h | Change | 95% CI |
|---|---:|---:|---:|---|
| low | 57.2 | 57.2 | +0.0% | −0.9% to +0.8% |
| nominal | 117.9 | 117.6 | −0.2% | −0.8% to +0.3% |
| burst | 170.4 | 207.6 | +21.8% | +18.1% to +25.5% |
| saturated | 181.6 | 225.4 | +24.1% | +19.6% to +29.0% |
| blocked | 177.6 | 222.1 | +25.1% | +19.8% to +30.5% |
| retry | 171.3 | 219.5 | +28.1% | +22.6% to +35.0% |
| **all six, equal weight** | 146.0 | 174.9 | **+19.8%** | +17.2% to +22.4% |

Reading these numbers:

- **These are this build's own measurements.** They are not a reproduction of
  any earlier experiment, and the code was not tuned toward a target figure.
- The pooled figure depends on the profile mix, which is an arbitrary equal
  weighting. Below saturation the variant completes the same work (throughput
  is capped by arrivals) and only shortens cycle time; the gain appears when
  the fleet is the bottleneck.
- Ablations: station-aware assignment alone gives +13.3%, congestion-aware
  routing alone +8.8%, backoff alone +0.1% (it removes retry-exhaustion
  failures rather than adding throughput: 90 failed tasks under baseline, 0
  under the variant).
- Swap deadlocks are frequent on this layout (about 45 per 30-minute baseline
  run) and are resolved by retreat. That is a property of single-capacity
  aisles and this dispatcher, and it is part of what the policies are measured on.
- Results come from an idealised kinematic model: no slip, no sensor noise, no
  localization error. They say nothing about a physical fleet.

## Differences from the reference design

- The headless runner lives in `warehouse_orchestrator` (engine + CLI) rather
  than in a separate package, so one code path serves both headless and ROS runs.
- Navigation is a custom per-edge `NavigateEdge` action with a simple
  turn-then-drive follower, not Nav2. There is no lidar or obstacle sensing;
  a physical obstacle is detected as a stall.
- Localization is odometry plus the known start pose.
- Under ROS, faults that need hooks inside the robot (`nav_abort`,
  `nav_stall`, `odom_dropout`, `edge_obstacle`, `clock_stall`) are logged as
  `FAULT_UNSUPPORTED`; they are implemented only in the headless backend.
- `scenario.schema.json` is generated from the tables in `validation.py`, which
  remains the authority (it also checks references, reachability and the world).

## Not a safety system

The stop logic here is control software exercised in simulation. It is not a
safety function, has no certification, and its stopping-distance figures apply
only to the simulated robot model.
