#!/usr/bin/env python3
"""Parameter identification from hopstan_bench and drop logs.

    python -m tools.identify coast   knee_coast.csv
    python -m tools.identify step    knee_step.csv
    python -m tools.identify sweep   knee_sweep.csv
    python -m tools.identify stretch knee_stretch.csv
    python -m tools.identify levels  knee_levels.csv --lever 0.10 --grams 118,240,...
    python -m tools.identify drop    drop.csv

Every command prints the values with their fit error. With --save the values
go to params/identified.toml, which the simulator, the model generator and the
controller accept through --params, and the result to bench/results/robot/.
"""

from __future__ import annotations

import argparse
import json
import subprocess
import tempfile
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

from sim import build_model
from tools import logs, params

ROOT = params.ROOT
RESULTS = ROOT / "bench" / "results" / "robot"
WINDOW = 10  # samples


@dataclass
class Fit:
    values: dict[str, float]  # keys of the parameter file
    error: dict[str, float]  # residuals and other quality numbers
    extra: dict[str, float] = field(default_factory=dict)


def coast(log: logs.Log, p: dict) -> Fit:
    """J dw = (kt i - Tc sign(w) - B w) dt, summed over 10 ms windows."""
    section = "wheel" if log.meta["motor"] == "wheel" else "leg_motor"
    kt = p[section]["kt"]
    t, w, i = log["t"], log["vel"], log["current"]
    n = (len(t) - 1) // WINDOW * WINDOW
    dt = np.diff(t)[:n]
    mean = lambda x: 0.5 * (x[:n] + x[1 : n + 1])  # noqa: E731
    total = lambda x: np.sum((x * dt).reshape(-1, WINDOW), axis=1)  # noqa: E731
    dw = w[WINDOW : n + 1 : WINDOW] - w[:n:WINDOW]
    wm = mean(w)
    moving = np.min(np.abs(wm).reshape(-1, WINDOW), axis=1) > 1.0  # skip stiction and reversals
    # Unknowns relative to J: dw = (kt/J) sum(i) - (Tc/J) sum(sign) - (B/J) sum(w)
    a = np.column_stack([kt * total(mean(i)), -total(np.sign(wm)), -total(wm)])[moving]
    if len(a) < 20:
        raise ValueError("the motor hardly moved, increase --amplitude")
    x, *_ = np.linalg.lstsq(a, dw[moving], rcond=None)
    inertia = 1.0 / x[0]
    key = "inertia" if section == "wheel" else "rotor_inertia"
    residual = logs.rms(a @ x - dw[moving]) / logs.rms(dw[moving])
    return Fit(
        {
            f"{section}.{key}": inertia,
            f"{section}.friction": max(x[1] * inertia, 0.0),
            f"{section}.damping": max(x[2] * inertia, 0.0),
        },
        {"relative_residual": residual},
    )


def step(log: logs.Log, _: dict) -> Fit:
    """Time from sending a torque step until the current has covered half of it.

    A log row holds the command sent after its telemetry was sampled, so the
    delay is counted from the row's own time stamp plus the collection time.
    """
    t, u, i = log["t"], log["tau_cmd"], log["current"]
    delays = []
    for k in np.flatnonzero(np.abs(np.diff(u)) > 1e-9) + 1:
        seg = slice(k, k + 40)
        if k < 20 or k + 40 > len(t):
            continue
        before, after = np.mean(i[k - 10 : k]), np.mean(i[k + 20 : k + 40])
        x = (i[seg] - before) / (after - before)
        j = int(np.argmax(x > 0.5))
        if j == 0:
            continue
        crossing = t[k + j - 1] + (0.5 - x[j - 1]) / (x[j] - x[j - 1]) * (t[k + j] - t[k + j - 1])
        delays.append(crossing - t[k] - log["collect_time"][k])
    if not delays:
        raise ValueError("no current steps found")
    d = np.array(delays)
    return Fit(
        {"timing.command_delay": float(np.median(d))},
        {"std_ms": 1e3 * float(np.std(d)), "max_ms": 1e3 * float(np.max(d)), "edges": len(d)},
    )


def sweep(log: logs.Log, p: dict) -> Fit:
    """Half of the torque difference between both directions is friction.

    The cable couples the knee motor to the knee with the ratio, the hip is
    held. Gravity and the shank cancel because both directions pass the same
    positions.
    """
    kt, ratio = p["leg_motor"]["kt"], p["capstan"]["ratio"]
    pos, vel, tau, ref = log["pos"], log["vel"], kt * log["current"], log["pos_cmd"]
    dref = np.gradient(ref, log["t"])
    speeds = np.array(sorted({round(s, 2) for s in np.abs(dref) if s > 0.05}))
    speeds = np.array([s for s in speeds if np.mean(np.isclose(np.abs(dref), s, atol=0.03)) > 0.05])
    levels = []
    for s in speeds:
        if levels and abs(s - levels[-1]) < 0.1:
            continue
        levels.append(s)
    lo, hi = np.min(ref), np.max(ref)
    middle = (pos > lo + 0.2 * (hi - lo)) & (pos < hi - 0.2 * (hi - lo))
    edges = np.linspace(lo + 0.2 * (hi - lo), hi - 0.2 * (hi - lo), 13)
    friction, speed_used = [], []
    for s in levels:
        sel = middle & np.isclose(np.abs(dref), s, atol=0.05) & (np.abs(vel - dref) < 0.5 * s)
        up, down = sel & (dref > 0), sel & (dref < 0)
        halves = []
        for a, b in zip(edges[:-1], edges[1:], strict=True):
            cell = (pos >= a) & (pos < b)
            if np.any(up & cell) and np.any(down & cell):
                halves.append(0.5 * (np.mean(tau[up & cell]) - np.mean(tau[down & cell])))
        if halves:
            friction.append(float(np.mean(halves)))
            speed_used.append(s)
    if len(friction) < 2:
        raise ValueError("need at least two speeds with motion in both directions")
    a = np.column_stack([np.ones(len(friction)), speed_used])
    (tc, b), *_ = np.linalg.lstsq(a, np.array(friction), rcond=None)
    # Motor side to knee side, without the motor's own share.
    tc_knee = ratio * (tc - p["leg_motor"]["friction"])
    b_knee = ratio**2 * (b - p["leg_motor"]["damping"])
    return Fit(
        {"capstan.friction": max(tc_knee, 0.0), "capstan.damping": max(b_knee, 0.0)},
        {"residual_mNm": 1e3 * logs.rms(a @ [tc, b] - friction), "speeds": len(friction)},
        {"motor_side_coulomb": float(tc), "motor_side_viscous": float(b)},
    )


def stretch(log: logs.Log, p: dict) -> Fit:
    """Slope of motor angle over torque with the knee blocked."""
    tau, pos = p["leg_motor"]["kt"] * log["current"], log["pos"]
    peak = np.max(np.abs(tau))
    rising = np.gradient(log["tau_cmd"], log["t"]) > 0
    slopes, offsets = [], []
    for branch in (rising, ~rising):  # separately, friction shifts the branches
        sel = branch & (np.abs(tau) > 0.15 * peak) & (np.abs(tau) < 0.9 * peak)
        c = np.polyfit(tau[sel], pos[sel], 1)
        slopes.append(c[0])
        offsets.append(c[1])
    slope = float(np.mean(slopes))
    return Fit(
        {"capstan.stiffness": 1.0 / slope},
        {"branch_difference_percent": 100 * abs(slopes[0] - slopes[1]) / slope},
        {"hysteresis_mrad": 1e3 * abs(offsets[0] - offsets[1])},
    )


def levels(log: logs.Log, p: dict, lever: float, grams: list[float]) -> Fit:
    """Torque constant from a lever on a scale; the slope ignores the lever's weight."""
    section = "wheel" if log.meta["motor"] == "wheel" else "leg_motor"
    current = []
    for k in range(len(grams)):
        sel = (log["t"] > 3.0 * k + 1.0) & (log["t"] < 3.0 * k + 2.9)
        if not np.any(sel):
            raise ValueError("more scale readings than torque levels")
        current.append(np.mean(log["current"][sel]))
    torque = 9.81 * lever * np.array(grams) / 1000.0
    c = np.polyfit(np.abs(current), torque, 1)
    return Fit(
        {f"{section}.kt": float(c[0])},
        {"residual_mNm": 1e3 * logs.rms(np.polyval(c, np.abs(current)) - torque)},
        {"kt_in_file": p[section]["kt"]},
    )


# --- landing ---------------------------------------------------------------

# The boom bearing friction changes the landing too little to be fitted here.
DROP_KEYS = ("capstan.friction", "contact.damping")
DROP_TIME = 0.6  # s after the first touchdown
GRID = 0.002


def drop_curves(log: logs.Log, complete: bool = True) -> np.ndarray:
    """Hip height and leg length on a fixed grid, aligned at the first touchdown.

    With complete=False a run that ended early (safety stop) keeps its last
    values, which gives the optimizer a large but finite error.
    """
    stance = np.flatnonzero(log["phase"] != logs.FLIGHT)
    if len(stance) == 0:
        raise ValueError("no touchdown in the log")
    t = log["t"] - log["t"][stance[0]]
    grid = np.arange(-0.03, DROP_TIME, GRID)
    if complete and t[-1] < DROP_TIME:
        raise ValueError(f"the log ends less than {DROP_TIME} s after the touchdown")
    return np.concatenate([np.interp(grid, t, log["z_true"]), np.interp(grid, t, log["r"])])


def release_height(log: logs.Log, p: dict) -> float:
    """Foot clearance before the release."""
    held = log["t"] < log["t"][0] + 0.9
    return float(np.median(log["z_true"][held])) - params.touchdown_height(p)


def simulate_drop(values: dict[str, float], height: float, base: Path, binary: Path) -> logs.Log:
    quiet = [f"sensors.{k}_noise=0" for k in ("velocity", "current", "accel", "gyro")]
    with tempfile.TemporaryDirectory() as tmp:
        model, out = Path(tmp) / "model.xml", Path(tmp) / "log.csv"
        model.write_text(build_model.build(params.load(base, values)))
        cmd = [
            str(binary),
            "--params",
            str(base),
            "--model",
            str(model),
            "--behavior",
            "drop",
            "--start-height",
            f"{height:.5f}",
            "--duration",
            "2.5",
            "--log",
            str(out),
        ]
        for item in quiet + [f"{k}={v:.8g}" for k, v in values.items()]:
            cmd += ["--plant", item]
        run = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True)
        if run.returncode == 2:
            raise RuntimeError(run.stderr)
        return logs.load(out)


def drop(log: logs.Log, p: dict, base: Path = params.NOMINAL, binary: Path = ROOT / "build" / "hopstan_sim") -> Fit:
    measured = drop_curves(log)
    height = release_height(log, p)
    start = {k: p[k.split(".")[0]][k.split(".")[1]] for k in DROP_KEYS}

    def residual(x: np.ndarray) -> np.ndarray:
        values = {k: float(np.exp(v)) for k, v in zip(DROP_KEYS, x, strict=True)}
        return (drop_curves(simulate_drop(values, height, base, binary), complete=False) - measured) / 0.001

    x0 = np.log([start[k] for k in DROP_KEYS])
    r = least_squares(
        residual, x0, diff_step=0.05, bounds=(x0 - np.log(20), x0 + np.log(20)), loss="soft_l1", max_nfev=15
    )
    values = {k: float(np.exp(v)) for k, v in zip(DROP_KEYS, r.x, strict=True)}
    n = len(measured) // 2
    before, after = residual(x0), residual(r.x)
    return Fit(
        values,
        {
            "z_rmse_mm": logs.rms(after[:n]),
            "leg_rmse_mm": logs.rms(after[n:]),
            "z_rmse_mm_before": logs.rms(before[:n]),
            "leg_rmse_mm_before": logs.rms(before[n:]),
        },
        {"release_height_m": height},
    )


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("test", choices=["coast", "step", "sweep", "stretch", "levels", "drop"])
    ap.add_argument("log", type=Path)
    ap.add_argument("--params", type=Path, help="starting values (default: identified.toml if present)")
    ap.add_argument("--lever", type=float, help="m, distance of the scale from the motor axis")
    ap.add_argument("--grams", help="scale readings of the torque levels, comma separated")
    ap.add_argument("--save", action="store_true")
    args = ap.parse_args()
    base = args.params or (params.IDENTIFIED if params.IDENTIFIED.exists() else params.NOMINAL)
    p, log = params.load(base), logs.load(args.log)
    if args.test == "levels":
        if args.lever is None or not args.grams:
            ap.error("levels needs --lever and --grams")
        fit = levels(log, p, args.lever, [float(g) for g in args.grams.split(",")])
    elif args.test == "drop":
        fit = drop(log, p, base)
    else:
        fit = {"coast": coast, "step": step, "sweep": sweep, "stretch": stretch}[args.test](log, p)
    result = {"test": args.test, "log": args.log.name, "values": fit.values, "fit": fit.error, "extra": fit.extra}
    print(json.dumps(result, indent=2))
    if args.save:
        params.store(fit.values, f"{args.test} test, {args.log.name}")
        RESULTS.mkdir(parents=True, exist_ok=True)
        motor = log.meta.get("motor", "robot")
        (RESULTS / f"identify_{args.test}_{motor}.json").write_text(json.dumps(result, indent=2) + "\n")


if __name__ == "__main__":
    main()
