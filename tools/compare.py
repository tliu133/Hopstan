#!/usr/bin/env python3
"""Simulation against robot for the same command.

    python -m tools.compare hop  robot_10cm.csv [robot_14cm.csv ...]
    python -m tools.compare drop robot_drop.csv

hop: repeats every robot log in simulation with its height, speed and number
of hops and compares the mean apex height. drop: compares the leg length and
the rebound height after a passive landing. Results go to
bench/results/robot/sim_vs_robot_*.json with --save.
"""

from __future__ import annotations

import argparse
import json
import tempfile
from pathlib import Path

import numpy as np

from tools import experiments, identify, logs, metrics, params


def compare_hop(path: Path, base: Path) -> dict:
    p = params.load(base)
    robot = metrics.summary(logs.load(path), p)
    if "height_mean_cm" not in robot:
        raise SystemExit(f"{path}: too few steady hops")
    log = logs.load(path)
    run = experiments.Run(
        "compare",
        float(log["height_target"][-1]),
        float(log["speed_target"][-1]),
        hops=min(robot["hops_total"], 100),
        wheel=log.meta.get("wheel", "on"),
    )
    with tempfile.TemporaryDirectory(prefix="tmp") as tmp:
        sim = experiments.execute(run, base, Path(tmp))
    return {
        "log": path.name,
        "height_command_cm": robot["height_target_cm"],
        "speed_command_m_s": robot["speed_target_m_s"],
        "robot_height_mean_cm": robot["height_mean_cm"],
        "sim_height_mean_cm": sim["height_mean_cm"],
        "difference_cm": sim["height_mean_cm"] - robot["height_mean_cm"],
    }


def compare_drop(path: Path, base: Path) -> dict:
    p, log = params.load(base), logs.load(path)
    height = identify.release_height(log, p)
    sim = identify.simulate_drop({}, height, base, experiments.BINARY)
    a, b = identify.drop_curves(log), identify.drop_curves(sim, complete=False)
    n = len(a) // 2
    after = slice(int(0.1 / identify.GRID), n)  # rebound, after the compression
    return {
        "log": path.name,
        "release_height_cm": 100 * height,
        "leg_length_rmse_mm": 1e3 * logs.rms(a[n:] - b[n:]),
        "hip_height_rmse_mm": 1e3 * logs.rms(a[:n] - b[:n]),
        "robot_rebound_cm": 100 * float(np.max(a[after])) - 100 * params.touchdown_height(p),
        "sim_rebound_cm": 100 * float(np.max(b[after])) - 100 * params.touchdown_height(p),
    }


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("kind", choices=["hop", "drop"])
    ap.add_argument("logs", type=Path, nargs="+")
    ap.add_argument("--params", type=Path, default=params.IDENTIFIED if params.IDENTIFIED.exists() else params.NOMINAL)
    ap.add_argument("--save", action="store_true")
    args = ap.parse_args()
    fn = compare_hop if args.kind == "hop" else compare_drop
    result = {"kind": args.kind, "params": args.params.name, "runs": [fn(x, args.params.resolve()) for x in args.logs]}
    print(json.dumps(result, indent=2))
    if args.save:
        identify.RESULTS.mkdir(parents=True, exist_ok=True)
        (identify.RESULTS / f"sim_vs_robot_{args.kind}.json").write_text(json.dumps(result, indent=2) + "\n")


if __name__ == "__main__":
    main()
