#!/usr/bin/env python3
"""Fill the results table of the README from bench/results/.

python -m tools.results_table           # print
python -m tools.results_table --update
python -m tools.results_table --check   # fail if the README is stale
"""

from __future__ import annotations

import argparse
import json
import sys
from collections.abc import Callable

from tools import params

RESULTS = params.ROOT / "bench" / "results"
README = params.ROOT / "README.md"
BEGIN, END = "<!-- results:begin -->", "<!-- results:end -->"
TODO = "未测"


def load(where: str, name: str) -> dict | None:
    path = RESULTS / where / f"{name}.json"
    return json.loads(path.read_text()) if path.exists() else None


def pick(data: dict, **conditions) -> list[dict]:
    runs = [r for r in data["runs"] if all(r[k] == v for k, v in conditions.items())]
    if not runs:
        raise SystemExit(f"{data['experiment']}: no run with {conditions}")
    return runs


def span(runs: list[dict], key: str, digits: int) -> str:
    values = [f"{r[key]:.{digits}f}" for r in runs if key in r]
    if not values:
        return "跳不稳"
    lo, hi = min(values, key=float), max(values, key=float)
    return lo if lo == hi else f"{lo}–{hi}"


def hops(runs: list[dict]) -> str:
    lo, hi = min(r["hops_total"] for r in runs), max(r["hops_total"] for r in runs)
    return f"{lo}" if lo == hi else f"{lo}–{hi}"


def simulation_cells() -> dict[str, str]:
    cont, high, hold = (load("sim", n) for n in ("continuous", "max_height", "height_hold"))
    wheel, est = load("sim", "wheel"), load("sim", "estimator")
    c18 = pick(cont, height_command_cm=18.0)
    done = all(r["trip"] == 0 for r in c18)
    best = max(r["height_mean_cm"] for r in high["runs"] if r["trip"] == 0 and "height_mean_cm" in r)
    speeds = [pick(hold, height_command_cm=18.0, speed_command_m_s=v) for v in (0.0, 0.3, 0.6)]
    low = {w: pick(wheel, height_command_cm=6.0, wheel=w) for w in ("on", "locked")}
    top = {w: pick(wheel, height_command_cm=18.0, wheel=w) for w in ("on", "locked")}
    ukf = pick(est, height_command_cm=18.0, state="ukf")
    ekf = pick(est, height_command_cm=18.0, state="ekf")
    return {
        "hops": f"{hops(c18)} 跳后按设定停止，没有失败（18 cm）" if done else f"{hops(c18)} 跳",
        "max_height": f"{best:.1f} cm",
        "height": " / ".join(span(r, "height_rms_error_cm", 2) for r in speeds) + " cm（18 cm，0 / 0.3 / 0.6 m/s）",
        "speed": f"指令 0.6 时平均 {span(speeds[2], 'speed_mean_m_s', 2)} m/s",
        "wheel_low": f"{span(low['locked'], 'pitch_flight_rms_deg', 1)}° → "
        f"{span(low['on'], 'pitch_flight_rms_deg', 1)}°（6 cm）",
        "wheel_high": f"锁住 {hops(top['locked'])} 跳后摔倒，"
        f"开启 {span(top['on'], 'pitch_flight_rms_deg', 1)}°（18 cm）",
        "estimate": f"UKF {span(ukf, 'z_estimate_rmse_cm', 2)} cm，EKF {span(ekf, 'z_estimate_rmse_cm', 2)} cm"
        "（对比仿真真值）",
    }


def robot_cell(name: str, text: Callable[[dict], str]) -> str:
    data = load("robot", name)
    return text(data) if data else TODO


def wheel_robot() -> str:
    on, locked = load("robot", "wheel_on"), load("robot", "wheel_locked")
    if not on or not locked:
        return TODO
    return f"{locked['pitch_flight_rms_deg']:.1f}° → {on['pitch_flight_rms_deg']:.1f}°"


def table() -> str:
    s = simulation_cells()
    rows = [
        ("整机质量", "0.9 kg", "0.9 kg（模型参数，不是结果）", robot_cell("weight", lambda d: f"{d['kg']:.3f} kg")),
        ("连续跳跃", "200 次以上", s["hops"], robot_cell("continuous", lambda d: f"{d['hops_total']} 跳")),
        ("最高腾空高度", "18 cm", s["max_height"], robot_cell("max_height", lambda d: f"{d['height_mean_cm']:.1f} cm")),
        ("高度保持误差 RMS", "1.2 cm", s["height"],
         robot_cell("height_hold", lambda d: f"{d['height_rms_error_cm']:.2f} cm")),
        ("前进速度", "0.6 m/s", s["speed"], robot_cell("height_hold", lambda d: f"{d['speed_mean_m_s']:.2f} m/s")),
        ("控制周期", "1 kHz", "不适用",
         robot_cell("loop_timing", lambda d: "p99 {p99:.3f} ms，最大 {max:.3f} ms".format(**d["loop_period_ms"]))),
        ("仿真和真机的高度差", "小于 2 cm", "不适用",
         robot_cell("sim_vs_robot_hop", lambda d: f"最大 {max(abs(r['difference_cm']) for r in d['runs']):.1f} cm")),
        ("腾空俯仰误差 RMS，轮子锁住 → 开启", "11° → 3°", f"{s['wheel_low']}；{s['wheel_high']}",
         wheel_robot()),
        ("高度估计误差 RMSE", "0.8 cm（对比视频）", s["estimate"],
         robot_cell("video_height", lambda d: f"{d.get('ukf_rmse_cm', d['ukf_rmse_without_bias_cm']):.2f} cm")),
    ]  # fmt: skip
    lines = ["| 指标 | 目标 | 仿真 | 真机 |", "|---|---|---|---|"]
    return "\n".join(lines + ["| " + " | ".join(r) + " |" for r in rows])


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--update", action="store_true")
    ap.add_argument("--check", action="store_true")
    args = ap.parse_args()
    if not (args.update or args.check):
        print(table())
        return 0
    text = README.read_text()
    head, rest = text.split(BEGIN)
    new = f"{head}{BEGIN}\n{table()}\n{END}{rest.split(END)[1]}"
    if args.check:
        if new != text:
            print("README results are stale, run python -m tools.results_table --update", file=sys.stderr)
        return int(new != text)
    README.write_text(new)
    return 0


if __name__ == "__main__":
    sys.exit(main())
