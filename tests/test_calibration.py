"""First-use checks without serial devices or changes to system packages."""
import os
from pathlib import Path
import shlex
import subprocess
import sys
from unittest.mock import Mock
import xml.etree.ElementTree as ET

import pytest

from microchick.calibration import calib, check

ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize("guide", ["README.md", "docs/bringup.md"])
def test_numpy_install_is_conditional(guide):
    lines = (ROOT / guide).read_text().splitlines()
    installs = [line for line in lines if "apt install" in line and "python3-numpy" in line]
    assert installs
    for line in installs:
        probe, fallback = line.split(" || ")
        assert shlex.split(probe) == ["/usr/bin/python3", "-c", "import numpy", "2>/dev/null"]
        assert shlex.split(fallback) == ["apt", "install", "-y", "python3-numpy"]
    assert "python3-numpy" not in [d.text for d in ET.parse(ROOT / "package.xml").findall("system_depend")]


def positions(**angles):
    return {name: angles.get(name, 0.0) for name in check.MOTORS}


@pytest.fixture
def saved(tmp_path, monkeypatch):
    path = tmp_path / "my robot.json"
    c = calib.load(path)
    c["ports"].update(can="simulated", imu="simulated")
    for step in ("ports", "signs", "hip_zero"):
        calib.mark(c, step)
    c["motors"]["hip_l"]["offset"] = 0.4
    calib.save(c, str(path))
    monkeypatch.setattr(check, "open_bus", lambda c: Mock())
    return path


def refused(path, step, *flags):
    before = path.read_bytes()
    with pytest.raises(SystemExit) as exc:
        check.main([step, "--calib", str(path), *flags])
    lines = str(exc.value.code).splitlines()
    assert len(lines) == 2 and "Traceback" not in str(exc.value)
    assert lines[1].startswith("重试命令：")
    assert shlex.split(lines[1].split("：", 1)[1]) == ["microchick-check", step, "--calib", str(path), *flags]
    assert path.read_bytes() == before
    return lines[0]


@pytest.mark.parametrize("noise", [0, 0.01, 0.299])
def test_no_motion_on_right_leg_is_not_a_swapped_id(noise, saved, monkeypatch):
    prompts = []
    monkeypatch.setattr("builtins.input", prompts.append)
    monkeypatch.setattr(check, "read_motors", Mock(side_effect=[
        positions(), positions(hip_l=0.5), positions(), positions(hip_l=-noise),
    ]))
    reason = refused(saved, "signs")
    assert "没检测到动作" in reason and "右腿" in reason and "ID" not in reason
    for i, side in [(0, "左腿"), (2, "右腿")]:
        assert side in prompts[i] and "把腿拉长" in prompts[i] and "起点" in prompts[i]
        assert side in prompts[i + 1] and "收腿约 30°" in prompts[i + 1]


def test_wheel_uses_its_own_motion_threshold(saved, monkeypatch):
    monkeypatch.setattr("builtins.input", lambda _: "")
    monkeypatch.setattr(check, "read_motors", Mock(side_effect=[
        positions(), positions(hip_l=0.5), positions(), positions(hip_r=-0.5), positions(), positions(wheel_r=1.99),
    ]))
    reason = refused(saved, "signs")
    assert "没检测到动作" in reason and "左轮" in reason and "ID" not in reason


def test_wrong_joint_still_reports_actual_movement(saved, monkeypatch):
    monkeypatch.setattr("builtins.input", lambda _: "")
    monkeypatch.setattr(check, "read_motors", Mock(side_effect=[positions(), positions(hip_r=0.5)]))
    reason = refused(saved, "signs")
    assert "左腿" in reason and "右髋" in reason and "电机 ID" in reason


def test_zero_prompts_before_sampling_and_uses_actual_readings(saved, monkeypatch):
    events = []
    distances = iter([97.5, 137.0, 103.5, 142.5])
    readings = iter(["97.5", "137", "103.5", "142.5"])

    def sample(*args):
        events.append("sample")
        angle = check.hip_angle_at(next(distances))
        return positions(hip_l=angle - 0.1, hip_r=angle + 0.2)

    def answer(text):
        events.append(text)
        return next(readings) if "只填数字" in text else ""

    monkeypatch.setattr(check, "read_motors", sample)
    monkeypatch.setattr("builtins.input", answer)
    check.main(["zero", "--calib", str(saved)])
    for i, side in [(0, "左腿"), (6, "右腿")]:
        assert side in events[i] and "约 100 mm" in events[i]
        assert side in events[i + 3] and "先把腿拉到约 140 mm 并扶稳" in events[i + 3]
        for j in (i, i + 3):
            assert events[j + 1] == "sample" and "实际距离" in events[j + 2]
    c = calib.load(saved)
    assert c["motors"]["hip_l"]["offset"] == pytest.approx(0.1)
    assert c["motors"]["hip_r"]["offset"] == pytest.approx(-0.2)


@pytest.mark.parametrize(("values", "reason"), [
    (["", ""], "数字"), (["", "140mm"], "数字"), (["", "nan"], "实际读数"),
    (["", "inf"], "实际读数"), (["", "60"], "超出腿长范围"),
    (["", "100", "", "114.9"], "15 mm"), (["", "100", "", "140"], "实际改变腿长"),
    ([EOFError()], "中止"), ([KeyboardInterrupt()], "中止"),
])
def test_bad_zero_input_preserves_calibration(saved, monkeypatch, values, reason):
    monkeypatch.setattr(check, "read_motors", Mock(return_value=positions()))
    monkeypatch.setattr("builtins.input", Mock(side_effect=values))
    assert reason in refused(saved, "zero")


def test_imu_retry_keeps_custom_options(saved, monkeypatch):
    monkeypatch.setattr(check, "Imu", Mock(side_effect=check.ImuError("未收到数据")))
    assert "IMU" in refused(saved, "imu", "--free")


def test_webpad_busy_is_actionable(saved, monkeypatch):
    from microchick.teleop import webpad
    monkeypatch.setattr(webpad, "WebPad", Mock(side_effect=OSError("address in use")))
    reason = refused(saved, "webpad")
    assert "停止遥控服务" in reason and "8080" in reason


def test_status_orders_steps_and_keeps_completion_marker(saved, capsys):
    from microchick.teleop import webpad
    c = calib.load(saved)
    check.show_status(c, str(saved))
    text = capsys.readouterr().out
    assert "待标定项：IMU 姿态、遥控按键" in text
    assert "下一步运行 microchick-check imu" in text
    calib.mark(c, "imu")
    calib.mark(c, "pad")
    check.show_status(c, str(saved))
    assert "下一步运行 microchick-check webpad" in capsys.readouterr().out
    c["pad"] = dict(webpad.PADMAP)
    check.show_status(c, str(saved))
    assert "标定已完成\nmissing: nothing" in capsys.readouterr().out


@pytest.mark.parametrize("arguments", [[], ["sign"], ["zero", "--calib"]])
def test_cli_argument_error_shows_how_to_retry(arguments, capsys):
    with pytest.raises(SystemExit) as exc:
        check.main(arguments)
    assert exc.value.code == 2
    reason, retry = capsys.readouterr().err.splitlines()
    assert "命令或参数有误" in reason
    assert retry == "重试命令：microchick-check --help"


def test_cli_prerequisite_error_has_no_traceback(tmp_path):
    path = tmp_path / "not calibrated.json"
    result = subprocess.run(
        [sys.executable, "-m", "microchick.calibration.check", "signs", "--calib", str(path)],
        env=dict(os.environ, PYTHONPATH=str(ROOT / "src")), capture_output=True, text=True,
    )
    assert result.returncode != 0 and not path.exists()
    assert "Traceback" not in result.stdout + result.stderr
    assert result.stderr.splitlines() == [
        "尚未识别串口，请先运行 " + calib.check_command("ports", path),
        "重试命令：" + calib.check_command("signs", path),
    ]
