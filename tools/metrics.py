#!/usr/bin/env python3
"""Numbers of one hopping log, for simulation and robot logs alike.

    python -m tools.metrics log.csv [--out result.json]

"true" values are the exact state in simulation and the boom encoders on the
robot. The hops during the set-point ramp are left out.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from tools import logs, params

SETTLE_HOPS = 6  # after the height and speed set-points stop changing


def steady_hops(log: logs.Log) -> list[logs.Hop]:
    """Hops after the set-point ramp plus some hops to settle."""
    hops = logs.hops(log)
    if not hops:
        return []
    h, v = log["height_target"], log["speed_target"]
    final = [i for i, x in enumerate(hops) if h[x.apex] == h[-1] and v[x.apex] == v[-1]]
    return hops[final[0] + SETTLE_HOPS :] if final else []


def percentiles(x: np.ndarray) -> dict[str, float]:
    return {name: float(np.percentile(x, q)) for name, q in [("p50", 50), ("p99", 99), ("p99_9", 99.9), ("max", 100)]}


def summary(log: logs.Log, p: dict) -> dict:
    steady = steady_hops(log)
    out: dict = {
        "source": log.meta.get("source", "?"),
        "hops_total": int(log["hops"][-1]),
        "hops_evaluated": len(steady),
        "trip": int(log["trip"][-1]),
        "duration_s": float(log["t"][-1] - log["t"][0]),
        "height_target_cm": 100 * float(log["height_target"][-1]),
        "speed_target_m_s": float(log["speed_target"][-1]),
        "hip_current_peak_A": float(np.max(np.abs(log["i0"]))),
        "knee_current_peak_A": float(np.max(np.abs(log["i1"]))),
        "temperature_max_C": float(max(np.max(log[f"temp{i}"]) for i in range(3))),
        "missed_cycles": int(np.sum(log["missed"] > 0)),
    }
    if not log.is_simulation:
        out["loop_period_ms"] = {k: 1e3 * v for k, v in percentiles(log["loop_dt"][1:]).items()}
        out["bus_round_trip_ms"] = {k: 1e3 * v for k, v in percentiles(log["collect_time"][1:]).items()}
        out["compute_time_ms"] = {k: 1e3 * v for k, v in percentiles(log["compute_time"][1:]).items()}
    if not steady:
        return out
    apex = logs.apex_heights(log, steady, params.touchdown_height(p))
    error = apex - np.array([log["height_target"][h.apex] for h in steady])
    span = slice(steady[0].liftoff, steady[-1].next_liftoff)
    flight = np.concatenate([np.arange(h.liftoff, h.touchdown) for h in steady])
    out |= {
        "height_mean_cm": 100 * float(np.mean(apex)),
        "height_rms_error_cm": 100 * logs.rms(error),
        "speed_mean_m_s": float(np.mean(log["vx_true"][span])),
        "pitch_flight_rms_deg": float(np.degrees(logs.rms(log["pitch_true"][flight]))),
        "stance_time_ms": 1e3 * float(np.mean([log["t"][h.next_liftoff] - log["t"][h.touchdown] for h in steady])),
        "z_estimate_rmse_cm": 100 * logs.rms(log["z"][span] - log["z_true"][span]),
        "vx_estimate_rmse_m_s": logs.rms(log["vx"][span] - log["vx_true"][span]),
        "pitch_estimate_rmse_deg": float(np.degrees(logs.rms(log["pitch"][span] - log["pitch_true"][span]))),
        "hip_current_rms_A": logs.rms(log["i0"][span]),
        "knee_current_rms_A": logs.rms(log["i1"][span]),
    }
    return out


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("log", type=Path)
    ap.add_argument("--params", type=Path, default=params.NOMINAL)
    ap.add_argument("--out", type=Path)
    args = ap.parse_args()
    text = json.dumps(summary(logs.load(args.log), params.load(args.params)), indent=2)
    print(text)
    if args.out:
        args.out.write_text(text + "\n")


if __name__ == "__main__":
    main()
