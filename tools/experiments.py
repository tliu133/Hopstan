#!/usr/bin/env python3
"""Simulation runs of the experiments, results in bench/results/sim/.

    python -m tools.experiments            # all
    python -m tools.experiments wheel      # one of them
    python -m tools.experiments --keep-logs logs/

Robot runs are evaluated one log at a time with tools.metrics and tools.compare
and are stored separately in bench/results/robot/.
"""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import tempfile
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from sim import build_model
from tools import logs, metrics, params

ROOT = params.ROOT
BINARY = ROOT / "build" / "hopstan_sim"
RESULTS = ROOT / "bench" / "results" / "sim"


@dataclass
class Run:
    label: str
    height: float
    speed: float = 0.0
    hops: int = 60
    wheel: str = "on"
    state: str = "ukf"
    seed: int = 1
    plant: dict[str, float] = field(default_factory=dict)  # deviations unknown to the controller


def execute(run: Run, base: Path, log_dir: Path) -> dict:
    name = f"{run.label}_h{100 * run.height:.0f}_v{run.speed:g}_{run.wheel}_{run.state}_s{run.seed}"
    name += "".join(f"_{k.replace('.', '-')}-{v:g}" for k, v in run.plant.items())
    model, log = log_dir / f"{name}.xml", log_dir / f"{name}.csv"
    model.write_text(build_model.build(params.load(base, run.plant)))
    cmd = [
        str(BINARY),
        "--params",
        str(base),
        "--model",
        str(model),
        "--height",
        f"{run.height}",
        "--speed",
        f"{run.speed}",
        "--hops",
        f"{run.hops}",
        "--wheel",
        run.wheel,
        "--state",
        run.state,
        "--seed",
        f"{run.seed}",
        "--log",
        str(log),
    ]
    for key, value in run.plant.items():
        cmd += ["--plant", f"{key}={value}"]
    done = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True)
    if done.returncode == 2:
        raise RuntimeError(done.stderr)
    result = metrics.summary(logs.load(log), params.load(base))
    if log_dir.name.startswith("tmp"):
        log.unlink()
    model.unlink()
    return {
        "label": run.label,
        "wheel": run.wheel,
        "state": run.state,
        "seed": run.seed,
        "height_command_cm": 100 * run.height,
        "speed_command_m_s": run.speed,
        "hops_requested": run.hops,
        "plant": run.plant,
        **result,
    }


SEEDS = (1, 2, 3)

EXPERIMENTS: dict[str, tuple[str, list[Run]]] = {
    "continuous": (
        "Hopping in place without a stop",
        [Run("continuous", h, hops=300, seed=s) for h in (0.10, 0.18) for s in SEEDS],
    ),
    "max_height": (
        "Height command raised until the robot no longer follows",
        [Run("max_height", h, hops=45) for h in np.round(np.arange(0.10, 0.29, 0.02), 2).tolist()],
    ),
    "height_hold": (
        "Apex height against the command at three speeds",
        [Run("height_hold", h, v, 70, seed=s) for h in (0.10, 0.18) for v in (0.0, 0.3, 0.6) for s in SEEDS],
    ),
    "wheel": (
        "Reaction wheel controlled and locked",
        [
            Run("wheel", h, hops=70, wheel=w, seed=s)
            for h in (0.06, 0.10, 0.18)
            for w in ("on", "locked")
            for s in SEEDS
        ],
    ),
    "estimator": (
        "UKF and EKF on the same runs",
        [
            Run("estimator", h, v, 70, state=k, seed=s)
            for h, v in ((0.10, 0.0), (0.18, 0.3))
            for k in ("ukf", "ekf")
            for s in SEEDS
        ],
    ),
    "robustness": (
        "Plant different from the parameters used by the controller, 15 cm",
        [
            Run("robustness", 0.15, 0.3, 70, plant=x)
            for x in (
                {},
                {"body.mass": 0.83},
                {"capstan.friction": 0.10},
                {"leg_motor.kt": 0.1058},
                {"capstan.stiffness": 12.0},
                {"capstan.stiffness": 7.5},
                {"timing.command_delay": 0.002},
                {"timing.command_delay": 0.003},
                {"contact.friction": 0.5},
                {"contact.damping": 20.0},
                {"boom.yaw_friction": 0.02},
            )
        ],
    ),
}


def commit() -> str:
    run = subprocess.run(["git", "describe", "--always", "--dirty"], cwd=ROOT, capture_output=True, text=True)
    return run.stdout.strip() or "unknown"


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("names", nargs="*", metavar="experiment", help=", ".join(EXPERIMENTS))
    ap.add_argument("--params", type=Path, default=params.NOMINAL)
    ap.add_argument("--keep-logs", type=Path)
    args = ap.parse_args()
    names = args.names or list(EXPERIMENTS)
    if unknown := set(names) - set(EXPERIMENTS):
        ap.error(f"unknown experiment {', '.join(unknown)}")
    RESULTS.mkdir(parents=True, exist_ok=True)
    base = args.params.resolve()
    with tempfile.TemporaryDirectory(prefix="tmp") as tmp, ThreadPoolExecutor(os.cpu_count()) as pool:
        log_dir = args.keep_logs.resolve() if args.keep_logs else Path(tmp)
        log_dir.mkdir(parents=True, exist_ok=True)
        jobs = {n: [pool.submit(execute, r, base, log_dir) for r in EXPERIMENTS[n][1]] for n in names}
        for name, futures in jobs.items():
            result = {
                "experiment": name,
                "description": EXPERIMENTS[name][0],
                "source": "simulation",
                "params": args.params.name,
                "commit": commit(),
                "runs": [f.result() for f in futures],
            }
            (RESULTS / f"{name}.json").write_text(json.dumps(result, indent=1) + "\n")
            print(f"{name}: {len(futures)} runs")


if __name__ == "__main__":
    main()
