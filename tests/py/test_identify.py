"""Identification on synthetic data with known parameters."""

import numpy as np
import pytest

from tools import identify, logs, params

DT = 0.001


def bench_log(motor: str, **columns) -> logs.Log:
    n = len(columns["t"])
    base = {k: np.zeros(n) for k in ("tau_cmd", "pos_cmd", "pos", "vel", "current", "collect_time")}
    return logs.Log({"motor": motor}, base | columns)


def test_coast_finds_inertia_and_friction(nominal):
    rng = np.random.default_rng(1)
    kt, inertia, tc, b = nominal["leg_motor"]["kt"], 5.2e-5, 0.008, 3e-5
    t = np.arange(0, 12, DT)
    torque = np.where(t % 2 < 0.1, np.where(t % 4 < 2, 0.03, -0.03), 0.0)
    w, vel = 0.0, []
    for tau in torque:
        for _ in range(10):
            drive = tau - b * w
            if w == 0.0 and abs(drive) <= tc:
                continue
            new = w + DT / 10 * (drive - tc * np.sign(w if w != 0 else drive)) / inertia
            w = 0.0 if w * new < 0 else new
        vel.append(w)
    log = bench_log(
        "knee",
        t=t,
        vel=np.array([0.0, *vel[:-1]]) + 0.05 * rng.normal(size=len(t)),
        current=torque / kt + 0.02 * rng.normal(size=len(t)),
    )
    fit = identify.coast(log, nominal).values
    assert fit["leg_motor.rotor_inertia"] == pytest.approx(inertia, rel=0.06)
    assert fit["leg_motor.friction"] == pytest.approx(tc, rel=0.1)


def test_step_finds_the_delay(nominal):
    t = np.arange(0, 5, DT)
    square = lambda x: np.where((x + 1e-6) % 0.1 < 0.05, 0.05, -0.05)  # noqa: E731
    delay, tau = 0.0016, 0.0002
    # First-order current response behind a pure delay; half of the step is
    # reached ln(2) time constants later.
    fine = np.arange(0, 5, DT / 20)
    u = np.where(fine > delay, square(fine - delay), 0.0)
    i, state = np.empty_like(fine), 0.0
    for k, x in enumerate(u):
        state += (x - state) * (1 - np.exp(-DT / 20 / tau))
        i[k] = state
    log = bench_log("knee", t=t, tau_cmd=square(t), current=i[::20])
    fit = identify.step(log, nominal)
    assert fit.values["timing.command_delay"] == pytest.approx(delay + tau * np.log(2), abs=0.0005)


def test_sweep_separates_friction_from_gravity(nominal):
    kt, ratio = nominal["leg_motor"]["kt"], nominal["capstan"]["ratio"]
    tc_knee, b_knee = 0.07, 0.01
    t0, pos, vel = [], [], []
    for w in (1.0, 2.0, 4.0):
        period = 8.0 / w
        u = np.arange(0, 2 * period, DT) % period
        up = u < period / 2
        pos.append(np.where(up, w * u, 8.0 - w * u))
        vel.append(np.where(up, w, -w))
        t0.append(len(u))
    pos, vel = np.concatenate(pos), np.concatenate(vel)
    t = np.arange(len(pos)) * DT
    motor = nominal["leg_motor"]
    tau = (motor["friction"] + tc_knee / ratio) * np.sign(vel) + (motor["damping"] + b_knee / ratio**2) * vel
    tau += 0.02 * np.sin(pos / 3)  # gravity of the shank
    fit = identify.sweep(bench_log("knee", t=t, pos=pos, vel=vel, pos_cmd=pos, current=tau / kt), nominal).values
    assert fit["capstan.friction"] == pytest.approx(tc_knee, rel=0.05)
    assert fit["capstan.damping"] == pytest.approx(b_knee, rel=0.1)


def test_stretch_ignores_the_hysteresis(nominal):
    t = np.arange(0, 12, DT)
    u = (t % 4) / 4
    tau = 0.5 * np.where(u < 0.25, 4 * u, np.where(u < 0.75, 2 - 4 * u, 4 * u - 4))
    pos = tau / 17.0 - 0.0006 * np.sign(np.gradient(tau))
    log = bench_log("knee", t=t, tau_cmd=tau, current=tau / nominal["leg_motor"]["kt"], pos=pos)
    fit = identify.stretch(log, nominal)
    assert fit.values["capstan.stiffness"] == pytest.approx(17.0, rel=0.01)
    assert fit.extra["hysteresis_mrad"] == pytest.approx(1.2, rel=0.1)


def test_levels_gives_the_torque_constant(nominal):
    t = np.arange(0, 30, DT)
    current = 0.85 * (1 + np.floor(t / 3))
    grams = [1000 * (0.11 * 0.85 * k + 0.02) / (9.81 * 0.1) for k in range(1, 11)]  # 0.02 N*m lever weight
    fit = identify.levels(bench_log("hip", t=t, current=current), nominal, 0.1, grams)
    assert fit.values["leg_motor.kt"] == pytest.approx(0.11, rel=1e-3)


def test_landing_fit_recovers_changed_parameters(simulator, nominal):
    truth = {"capstan.friction": 0.09, "contact.damping": 25.0}
    log = identify.simulate_drop(truth, 0.05, params.NOMINAL, simulator)
    fit = identify.drop(log, nominal, binary=simulator)
    for key, value in truth.items():
        assert fit.values[key] == pytest.approx(value, rel=0.15)
    assert fit.error["z_rmse_mm"] < 0.5


def test_values_are_written_back_with_their_source():
    text = "[a]\nx = 1.0  # (est)\n[b]\nx = 2.0\n"
    assert params.rewrite(text, {"b.x": 3.5}, "bench") == "[a]\nx = 1.0  # (est)\n[b]\nx = 3.5  # measured: bench\n"
    with pytest.raises(KeyError):
        params.rewrite(text, {"b.y": 1.0}, "bench")
