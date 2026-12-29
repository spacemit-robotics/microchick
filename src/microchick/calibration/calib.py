"""Per-robot calib.json, written by microchick-check and read by microchick-run.
  motors.<name>: q_model = sign * q_motor + offset (rad); torque_model = sign * torque_motor
  imu: R_mount (v_robot = R_mount @ v_imu), quat_conj (module quaternion is world->IMU)
  pad: event codes; ports: serial device paths (/dev/serial/by-id/... survive re-plugging)
  done: date of each calibration step; run.py refuses the hardware while one is missing."""
import copy
import json
import os
import shlex
import time

from microchick.paths import STATE
PATH = os.path.join(STATE, "calib.json")
# A missing calibration needs operator input. The supervisor must not keep restarting the controller.
EXIT_UNCALIBRATED = 78
STEPS = ("ports", "imu", "hip_zero", "signs", "pad")
DEFAULT = {
    "ports": {"can": None, "imu": None},
    "motors": {n: {"sign": 1, "offset": 0.0} for n in ("hip_l", "hip_r", "wheel_l", "wheel_r")},
    "imu": {"R_mount": [[1, 0, 0], [0, 1, 0], [0, 0, 1]], "quat_conj": False},
    "pad": {"vx_axis": None, "vx_sign": -1, "wz_axis": None, "wz_sign": -1,
            "start": None, "estop": None, "deadman": None, "h_up": None, "h_down": None},
    "done": {},
}


def load(path=PATH):
    c = copy.deepcopy(DEFAULT)
    if os.path.exists(path):
        user = json.load(open(path))
        for k, v in user.items():
            if isinstance(v, dict) and isinstance(c.get(k), dict):
                for kk, vv in v.items():
                    if isinstance(vv, dict) and isinstance(c[k].get(kk), dict):
                        c[k][kk].update(vv)
                    else:
                        c[k][kk] = vv
            else:
                c[k] = v
    return c


def missing(c):
    out = [s for s in STEPS if s not in c.get("done", {})]
    out += ["pad." + k for k, v in c["pad"].items() if v is None]
    return out


def check_command(step, path):
    cmd = f"microchick-check {step}"
    return cmd if path == PATH else f"{cmd} --calib {shlex.quote(str(path))}"


def calibration_hint(path=PATH):
    return f"请先运行 {check_command('status', path)} 完成标定"


def mark(c, step):
    c.setdefault("done", {})[step] = time.strftime("%Y-%m-%d %H:%M")


def save(c, path=PATH):
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump(c, f, indent=1)
    os.replace(tmp, path)
