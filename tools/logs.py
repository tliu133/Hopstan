"""Reading and slicing the CSV logs written by hopstan_sim and hopstan_hw."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np

FLIGHT, COMPRESSION, EXTENSION = 0, 1, 2


@dataclass
class Log:
    meta: dict[str, str]
    data: dict[str, np.ndarray]

    def __getitem__(self, name: str) -> np.ndarray:
        return self.data[name]

    @property
    def is_simulation(self) -> bool:
        return self.meta.get("source") == "simulation"


def load(path: str | Path) -> Log:
    meta: dict[str, str] = {}
    with open(path) as f:
        skip = 0
        for line in f:
            if not line.startswith("#"):
                header = line.strip().split(",")
                break
            key, _, value = line[1:].partition(":")
            meta[key.strip()] = value.strip()
            skip += 1
    values = np.loadtxt(path, delimiter=",", skiprows=skip + 1, ndmin=2)
    return Log(meta, dict(zip(header, values.T, strict=True)))


@dataclass
class Hop:
    """One hop: from a liftoff to the next one."""

    liftoff: int
    touchdown: int
    next_liftoff: int
    apex: int


def hops(log: Log, skip: int = 0) -> list[Hop]:
    """Complete hops, optionally without the first `skip` ones."""
    phase = log["phase"].astype(int)
    count = log["hops"].astype(int)
    lift = np.flatnonzero(np.diff(count) > 0) + 1
    out = []
    for a, b in zip(lift[:-1], lift[1:], strict=True):
        stance = np.flatnonzero(phase[a:b] != FLIGHT)
        if len(stance) == 0:
            continue
        td = a + int(stance[0])
        if td <= a:
            continue
        out.append(Hop(a, td, b, a + int(np.argmax(log["z_true"][a:td]))))
    return out[skip:]


def apex_heights(log: Log, selected: list[Hop], touchdown_height: float) -> np.ndarray:
    """Foot clearance at the apex with the leg at its touchdown length."""
    return np.array([log["z_true"][h.apex] for h in selected]) - touchdown_height


def rms(x: np.ndarray) -> float:
    return float(np.sqrt(np.mean(np.square(x)))) if len(x) else float("nan")
