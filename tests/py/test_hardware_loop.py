"""hopstan_hw and hopstan_bench against the firmware simulator.

Needs the actuator_sim program of canfd-joint-actuator; ACTUATOR_SIM can point
to it. The simulated motors run free, so nothing hops here: the tests cover the
bus, the drives and the start and stop sequence.
"""

import os
import subprocess
import time
from pathlib import Path

import numpy as np
import pytest

from tools import identify, logs, params

ROOT = params.ROOT
SIM = Path(os.environ.get("ACTUATOR_SIM", ROOT.parent / "canfd-joint-actuator/build/sim/actuator_sim"))
PORT = 29710

pytestmark = pytest.mark.skipif(
    not SIM.exists() or not (ROOT / "build/hopstan_hw").exists(), reason="actuator_sim or hopstan_hw is not built"
)


@pytest.fixture(scope="module")
def bus(tmp_path_factory):
    process = subprocess.Popen(
        [
            str(SIM),
            "--udp",
            str(PORT),
            "--ctrl-port",
            str(PORT + 1),
            "--nodes",
            "1,2,3",
            "--motor",
            "1:1",
            "--motor",
            "2:1",
            "--motor",
            "3:2",
            "--hopper-sensor",
            "4",
        ],
        stdout=subprocess.DEVNULL,
    )
    time.sleep(4)  # the drives align their encoders first
    zero = tmp_path_factory.mktemp("hw") / "zero.toml"
    try:
        assert run("hopstan_hw", zero, "--behavior", "zero").returncode == 0
        yield zero
    finally:
        process.terminate()
        process.wait()


def run(program: str, zero: Path, *options: str) -> subprocess.CompletedProcess:
    # The cycle is timed without real-time priority here, so allow more time
    # for the answers and more lost cycles than on the robot.
    return subprocess.run(
        [
            str(ROOT / "build" / program),
            "--can",
            f"udp:{PORT}",
            "--zero-file",
            str(zero),
            "--cpu",
            "-1",
            "--set",
            "hw.collect_timeout=0.0009",
            "--set",
            "hw.heartbeat_timeout_ms=100",
            *(["--set", "safety.max_missed_frames=50"] if program == "hopstan_hw" else []),
            *options,
        ],
        cwd=ROOT,
        stdin=subprocess.DEVNULL,
        capture_output=True,
        text=True,
        timeout=60,
    )


def test_hold_reaches_the_touchdown_pose_and_stops(bus, tmp_path, nominal):
    out = tmp_path / "hold.csv"
    done = run("hopstan_hw", bus, "--behavior", "hold", "--auto-start", "1.5", "--duration", "1", "--log", str(out))
    assert done.returncode == 0, done.stdout + done.stderr
    log = logs.load(out)
    holding = (log["t"] > 1.3) & (log["trip"] == 0)
    assert np.median(log["r"][holding]) == pytest.approx(nominal["leg"]["r_touchdown"], abs=0.001)
    assert log["trip"][-1] == 6  # stopped on request
    assert np.median(np.diff(log["t"])) == pytest.approx(0.001, abs=5e-5)


def test_coast_identifies_the_simulated_motor(bus, tmp_path, nominal):
    out = tmp_path / "coast.csv"
    done = run("hopstan_bench", bus, "--test", "coast", "--motor", "knee", "--log", str(out))
    assert done.returncode == 0, done.stdout + done.stderr
    fit = identify.coast(logs.load(out), nominal).values
    # actuator_sim uses the inertia of its motor profile, 4e-5 kg*m^2.
    assert fit["leg_motor.rotor_inertia"] == pytest.approx(4.0e-5, rel=0.1)


def test_a_missing_node_is_reported(bus):
    done = run("hopstan_hw", bus, "--behavior", "hold", "--set", "hw.sensor_node=9")
    assert done.returncode == 2
    assert "imu" in done.stderr
