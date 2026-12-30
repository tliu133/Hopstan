#!/usr/bin/env python3
"""Overview figure of a log.

python -m tools.plot_log log.csv [--from 5 --to 8] [--out overview.png]
"""

from __future__ import annotations

import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from tools import logs, params  # noqa: E402

DARK, BLUE, ORANGE = "#222222", "#1f6fb2", "#d9731a"


def plot(log: logs.Log, p: dict, t0: float, t1: float, out: Path) -> None:
    s = (log["t"] >= t0) & (log["t"] <= t1)
    if not np.any(s):
        raise SystemExit("no samples in this time range")
    t = log["t"][s]
    td = params.touchdown_height(p)
    fig, axes = plt.subplots(5, 1, figsize=(10, 11), sharex=True, constrained_layout=True)
    truth = "exact state" if log.is_simulation else "boom encoders"

    def pair(ax, name: str, scale: float, offset: float, label: str) -> None:
        ax.plot(t, scale * (log[f"{name}_true"][s] - offset), color=DARK, lw=1.4, label=truth)
        ax.plot(t, scale * (log[name][s] - offset), color=BLUE, lw=1.0, ls="--", label="estimate")
        ax.set_ylabel(label)

    pair(axes[0], "z", 100, td, "foot clearance (cm)")
    axes[0].plot(t, 100 * log["height_target"][s], color=ORANGE, lw=1.0, label="apex command")
    pair(axes[1], "vx", 1, 0, "speed (m/s)")
    axes[1].plot(t, log["speed_target"][s], color=ORANGE, lw=1.0, label="command")
    pair(axes[2], "pitch", np.degrees(1), 0, "pitch (deg)")
    axes[3].plot(t, 100 * log["r"][s], color=DARK, lw=1.2)
    axes[3].set_ylabel("leg length (cm)")
    axes[4].plot(t, log["i0"][s], color=BLUE, lw=0.9, label="hip")
    axes[4].plot(t, log["i1"][s], color=ORANGE, lw=0.9, label="knee")
    axes[4].set_ylabel("motor current (A)")
    axes[4].set_xlabel("time (s)")
    stance = log["phase"][s] != logs.FLIGHT
    for ax in axes:
        ax.fill_between(t, 0, 1, where=stance, transform=ax.get_xaxis_transform(), color="0.92", lw=0, zorder=0)
        ax.grid(color="0.9", lw=0.6)
        ax.spines[["top", "right"]].set_visible(False)
        if ax.get_legend_handles_labels()[0]:
            ax.legend(loc="lower right", bbox_to_anchor=(1, 0.98), borderaxespad=0, ncols=3, frameon=False, fontsize=8)
    source = "simulation" if log.is_simulation else "robot"
    axes[0].set_title(f"{source}, wheel {log.meta.get('wheel', '?')}; grey: stance", loc="left", fontsize=10)
    fig.savefig(out, dpi=140)
    plt.close(fig)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("log", type=Path)
    ap.add_argument("--from", dest="t0", type=float, default=0.0)
    ap.add_argument("--to", dest="t1", type=float, default=1e9)
    ap.add_argument("--params", type=Path, default=params.NOMINAL)
    ap.add_argument("--out", type=Path)
    args = ap.parse_args()
    out = args.out or args.log.with_suffix(".png")
    plot(logs.load(args.log), params.load(args.params), args.t0, args.t1, out)
    print(out)


if __name__ == "__main__":
    main()
