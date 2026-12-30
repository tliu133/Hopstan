"""The whole robot in MuJoCo."""

import subprocess
import sys

import mujoco
import numpy as np
import pytest

from tools import logs, metrics, params


def test_model_is_up_to_date_and_has_the_right_mass(nominal):
    assert subprocess.run([sys.executable, "sim/build_model.py", "--check"], cwd=params.ROOT).returncode == 0
    model = mujoco.MjModel.from_xml_path(str(params.ROOT / "sim/model/hopper.xml"))
    assert sum(model.body_mass) - nominal["boom"]["mass"] == pytest.approx(0.9, abs=1e-3)


@pytest.mark.parametrize("speed", [0.0, 0.6])
def test_hops_at_the_commanded_height_and_speed(simulate, nominal, speed):
    code, log = simulate("--height", "0.18", "--speed", str(speed), "--hops", "60")
    m = metrics.summary(log, nominal)
    assert code == 0 and m["hops_total"] == 60 and m["hops_evaluated"] >= 30
    assert m["height_rms_error_cm"] < 1.2
    assert m["speed_mean_m_s"] == pytest.approx(speed, abs=0.12)
    assert m["pitch_flight_rms_deg"] < 3.0
    assert m["z_estimate_rmse_cm"] < 0.8


def test_wheel_reduces_the_pitch_error(simulate, nominal):
    pitch = {}
    for wheel in ("on", "locked"):
        code, log = simulate("--height", "0.06", "--hops", "50", "--wheel", wheel)
        assert code == 0
        pitch[wheel] = metrics.summary(log, nominal)["pitch_flight_rms_deg"]
    assert pitch["on"] < 0.6 * pitch["locked"]


def test_ekf_also_hops(simulate):
    code, _ = simulate("--state", "ekf", "--hops", "30")
    assert code == 0


@pytest.mark.parametrize("behavior", ["stand", "squat"])
def test_supported_behaviors_keep_the_foot_on_the_ground(simulate, behavior):
    _, log = simulate("--behavior", behavior, "--duration", "4")
    late = log["t"] > 1.5
    assert log["trip"][-1] == 0
    # Single unloaded steps are allowed: the contact chatters when the joint
    # friction changes its sign.
    assert np.mean(log["foot_force"][late] < 2.0) < 0.005
    travel = np.ptp(log["r"][late])
    assert travel > 0.025 if behavior == "squat" else travel < 0.005


def test_controller_stays_inside_the_current_limit(simulate, nominal):
    _, log = simulate("--height", "0.24", "--hops", "30")
    limit = nominal["leg_motor"]["kt"] * nominal["leg_motor"]["current_limit"]
    torque_mode = log["mode1"] == 1
    assert np.max(np.abs(log["tau1"][torque_mode])) <= limit + 1e-5
    assert np.max(np.abs(log["i1"])) < nominal["leg_motor"]["current_limit"] + 0.5  # noise on top


def test_same_seed_gives_the_same_run(simulate):
    a, b = (simulate("--hops", "5", "--seed", "7")[1] for _ in range(2))
    assert np.array_equal(a["z"], b["z"])


def test_hops_are_split_at_the_liftoffs(simulate):
    _, log = simulate("--hops", "12")
    found = logs.hops(log)
    assert len(found) == 11
    for h in found:
        assert h.liftoff <= h.apex < h.touchdown < h.next_liftoff
