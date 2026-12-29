"""Test CLI interlocks before calibration, RT setup or hardware access."""
from pathlib import Path
import shutil
from types import SimpleNamespace
import time

import pytest

from microchick.control import config, run
from microchick.paths import ROOT
from microchick.policy import spec
from microchick.simulation.viewer import Game
from microchick.teleop.front import FAST, MODES


@pytest.mark.parametrize("option", ["--jump-key", "--jump", "--hip-thrust", "--jump-vmax"])
def test_no_fast_jump(option, tmp_path, capsys):
    renamed = tmp_path / "ordinary.npz"
    shutil.copyfile(MODES[FAST]["args"][1], renamed)
    with pytest.raises(SystemExit) as result:
        run.main(["--policy", str(renamed), "--vx-lim", "4:1", "--late-wheel-angles", option, "10"])
    assert result.value.code == 2
    assert "high-speed policy" in capsys.readouterr().err


def test_policy_spike_stops_before_devices_and_closes_console(tmp_path, monkeypatch):
    from microchick.simulation import checks

    calib = checks.calib_from(checks.TRUTH)
    calib["ports"].update(can="sim", imu="sim")
    for step in run.CAL.STEPS:
        run.CAL.mark(calib, step)
    path = tmp_path / "calib.json"
    run.CAL.save(calib, str(path))

    # A single missed deadline after warm-up must reject startup even with --no-rt.
    times = iter([0.0] * 11)
    late = (config.POLICY_MAX_MS + 1.0) / 1000
    clock = SimpleNamespace(strftime=time.strftime, perf_counter=lambda: next(times, late))
    monkeypatch.setattr(run, "time", clock)
    console = run.ports.Console()
    monkeypatch.setattr(run.ports, "Console", lambda path: console)
    try:
        with pytest.raises(SystemExit, match="policy too slow"):
            run.main(["--no-rt", "--calib", str(path), "--log-dir", str(tmp_path)],
                     devices=lambda _: pytest.fail("opened devices after a missed deadline"))
        assert not console.t.is_alive()
    finally:
        if console.t.is_alive():
            console.close()


@pytest.mark.parametrize("name", ["v5", "v9a", "v10bc", FAST])
def test_viewer_defaults(name):
    args = SimpleNamespace(policy=str(Path(ROOT) / "models" / name / "policy.npz"),
                           fast=False, build="skeleton", seed=1)
    ctl = Game(args).ctl
    if name == "v5":
        assert not ctl.auto_trim and not ctl.fric and not ctl.v_amax
    else:
        assert ctl.auto_trim and ctl.fric == (spec.FRIC_TAU, spec.FRIC_EPS, spec.FRIC_HZ)
        assert tuple(ctl.fric_w) == spec.FRIC_W
        assert ctl.v_amax == (config.V_FOLLOW_FAST if name == FAST else spec.V_AMAX)
