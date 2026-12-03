#!/usr/bin/env python3
"""Run the simulator without ROS 2 installed.

    python3 sim.py validate <scenario.json> [--world world.sdf]
    python3 sim.py run <scenario.json> [--policy baseline] [--out runs/]
    python3 sim.py generate --profile saturated --seed 1 -o scenario.json
    python3 sim.py analyze <events.jsonl> [--manifest manifest.json]
    python3 sim.py compare <baseline_dir> <variant_dir>

Inside a built ROS 2 workspace the same code is importable as the
warehouse_scenarios, warehouse_orchestrator and warehouse_analysis packages.
"""
import os
import sys

ROOT = os.path.dirname(os.path.abspath(__file__))
for _pkg in ("warehouse_scenarios", "warehouse_orchestrator", "warehouse_analysis"):
    _path = os.path.join(ROOT, "warehouse_ws", "src", _pkg)
    if _path not in sys.path:
        sys.path.insert(0, _path)

if __name__ == "__main__":
    from warehouse_orchestrator.cli import main
    sys.exit(main())
