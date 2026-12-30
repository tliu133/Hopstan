import subprocess
from pathlib import Path

import pytest

from tools import logs, params

ROOT = params.ROOT


@pytest.fixture(scope="session")
def simulator() -> Path:
    path = ROOT / "build" / "hopstan_sim"
    if not path.exists():
        pytest.skip("hopstan_sim is not built")
    return path


@pytest.fixture(scope="session")
def simulate(simulator, tmp_path_factory):
    """Runs hopstan_sim and returns (exit code, log)."""

    def run(*options: str) -> tuple[int, logs.Log]:
        out = tmp_path_factory.mktemp("sim") / "log.csv"
        done = subprocess.run([str(simulator), *options, "--log", str(out)], cwd=ROOT, capture_output=True, text=True)
        assert done.returncode != 2, done.stderr
        return done.returncode, logs.load(out)

    return run


@pytest.fixture(scope="session")
def nominal() -> dict:
    return params.load()
