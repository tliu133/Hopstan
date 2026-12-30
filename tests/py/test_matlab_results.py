"""The committed sizing table against a second implementation of the model."""

import csv
import math

import pytest
from scipy.integrate import solve_ivp

from tools import params


def test_vertical_slip_matches_the_table():
    with open(params.ROOT / "matlab/results/sizing_sweep.csv") as f:
        rows = list(csv.DictReader(f))
    assert rows
    names = list(rows[0])
    height = next(n for n in names if "height" in n.lower())
    stiffness = next(n for n in names if "stiff" in n.lower() or n.lower().startswith("k"))
    stance = next(n for n in names if "stance" in n.lower())
    mass = 0.9
    for row in rows[:: max(1, len(rows) // 5)]:
        h, k = float(row[height]), float(row[stiffness])
        h = h / 100 if h > 1 else h
        v = math.sqrt(2 * 9.81 * h)

        def lift(_, y):
            return y[0]

        lift.terminal, lift.direction = True, 1
        s = solve_ivp(
            lambda _, y, k=k: [y[1], -k * y[0] / mass - 9.81], (0, 1), [-1e-9, -v], events=lift, rtol=1e-9, atol=1e-10
        )
        assert float(row[stance]) == pytest.approx(1e3 * s.t_events[0][0], rel=0.02)
