"""Run each hardware-free scenario in its own process (signals, UDP, global tuning)."""
import os
from pathlib import Path
import subprocess
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]
CASES = sorted((ROOT / "tests/cases").glob("test_*.py"))
LONG = {"fast", "fast4", "rise", "jump", "yaw_hold", "lqr"}


def case(path):
    name = path.stem.removeprefix("test_")
    marks = []
    if name in LONG:
        marks.append(pytest.mark.simulation)
    if name == "webpad_page":
        marks.append(pytest.mark.browser)
    return pytest.param(path, marks=marks, id=name)


def scenario(*argv):
    env = dict(os.environ, PYTHONPATH=os.pathsep.join([str(ROOT / "src"), str(ROOT)]),
               MICROCHICK_ROOT=str(ROOT))
    subprocess.run([sys.executable, *argv], cwd=ROOT, env=env, check=True, timeout=1200)


@pytest.mark.parametrize("path", [case(path) for path in CASES])
def test_case(path):
    if path.name == "test_webpad_page.py" and os.environ.get("NO_CHROME") == "1":
        pytest.skip("browser explicitly skipped")
    scenario(path)


@pytest.mark.simulation
@pytest.mark.parametrize("build", ["skeleton", "full"])
def test_robot(build):
    scenario("-m", "microchick.simulation.checks", "all", "--build", build)
