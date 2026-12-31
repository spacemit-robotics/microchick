"""src/microchick/calibration/check.py procedures against fake hardware (same byte protocols, scripted 'user'):
  imu   : mounting rotation (square, and 3 deg off square) and quaternion convention come back as the truth
  signs : signs come back; a swapped motor id is refused
  zero  : offsets come back from two caliper readings (0.3 mm reading error); a wrong sign is refused"""
import math
import sys

import numpy as np


from microchick.calibration import calib as CAL
from microchick.calibration import check as CK
from microchick.control import config as C
from microchick.drivers import dm_motor as dm
from microchick.simulation import fakehw
from microchick.drivers.imu import Imu


def Ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def Rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


class World:
    def __init__(self):
        self.R, self.q = np.eye(3), {n: 0.0 for n, _, _ in C.MOTORS}

    def joint(self, name):
        return self.q[name], 0.0

    def body(self):
        return self.R, np.zeros(3), np.zeros(3)


def quiet(*a):
    pass


def rig(truth_motors):
    w, clock = World(), fakehw.VClock()
    motors = [
        fakehw.FakeMotor(n, s, m, "hip" if n.startswith("hip") else "wheel", **truth_motors[n]) for n, s, m in C.MOTORS
    ]
    bus = dm.MotorBus(
        fakehw.FakeCanBus(motors, w, clock, d_cmd=0.0005, d_fb=0.0005),
        [dm.Motor(n, s, m) for n, s, m in C.MOTORS],
        clock=clock,
    )

    def sleep(dt):
        return setattr(clock, "t", clock.t + dt)
    bus.read_limits(sleep=sleep)
    return w, bus, sleep


fails = []


def expect_error(fn, what):
    try:
        fn()
    except (RuntimeError, ValueError) as e:
        print("  ok   refused: %s -> %s" % (what, str(e)[:80]))
        return
    fails.append(what)
    print("  FAIL not refused: " + what)


# ---- imu
for Rm_true, conj_true, label in ((Rz(math.pi / 2) @ Ry(math.pi), True, "square, conj"),
                                  (Ry(0.05) @ Rz(-math.pi / 2), False, "3 deg off square, plain")):
    w, clock = World(), fakehw.VClock()
    dev = fakehw.SimImu(
        w, clock, R_mount=Rm_true, quat_conj=conj_true, delay=0.001, yaw0=1.1, gyro_bias=(0.004, -0.002, 0.001)
    )
    imu = Imu(transport=fakehw.ImuLink(dev), clock=clock)
    poses = iter([np.eye(3) @ Ry(0.02), Ry(math.radians(40))])       # "upright" is 1 deg off level

    def ask(prompt):
        w.R = next(poses)

    c = CAL.load("/nonexistent")
    c = CK.proc_imu(imu, c, ask, lambda dt: setattr(clock, "t", clock.t + dt), say=quiet)
    R = np.array(c["imu"]["R_mount"])
    square = min(CK.axis_rotations(), key=lambda A: CK.rot_angle(A, Rm_true))
    ok = np.allclose(R, square) and c["imu"]["quat_conj"] == conj_true
    print(
        "  %-4s imu %s: R_mount %s, conj %s"
        % ("ok" if ok else "FAIL", label, "= nearest square to the truth" if ok else R, c["imu"]["quat_conj"])
    )
    if not ok:
        fails.append("imu " + label)

# ---- signs
truth = {"hip_l": dict(sign=1, offset=0.37), "hip_r": dict(sign=-1, offset=-1.2),
         "wheel_l": dict(sign=-1, offset=0.0), "wheel_r": dict(sign=1, offset=2.0)}
moves = {"hip_l": 0.5 * CK.CROUCH_DIR, "hip_r": 0.5 * CK.CROUCH_DIR, "wheel_l": 3.0, "wheel_r": 3.0}


def run_signs(swap=False):
    w, bus, sleep = rig(truth)
    order = iter(["hip_l", "hip_r", "wheel_l", "wheel_r"])
    state = {"n": 0, "cur": None}

    def ask(prompt):
        state["n"] += 1
        if state["n"] % 2 == 1:
            state["cur"] = next(order)
        else:
            n = state["cur"]
            if swap and n == "hip_l":
                n = "hip_r"
            w.q[n] += moves[n]

    c = CAL.load("/nonexistent")
    return CK.proc_signs(bus, c, ask, sleep, say=quiet)


c = run_signs()
got = {n: c["motors"][n]["sign"] for n in truth}
ok = got == {n: truth[n]["sign"] for n in truth}
print("  %-4s signs: %s" % ("ok" if ok else "FAIL", got))
if not ok:
    fails.append("signs")
expect_error(lambda: run_signs(swap=True), "left leg moved, right hip motor answered")


# ---- zero
def run_zero(signs_ok=True, err=0.3):
    w, bus, sleep = rig(truth)
    c = CAL.load("/nonexistent")
    for n in truth:
        c["motors"][n]["sign"] = truth[n]["sign"] * (1 if signs_ok or n != "hip_r" else -1)
    CAL.mark(c, "signs")
    dists = iter([100.0, 141.0, 96.0, 137.0])
    cur = {}
    side = iter(["hip_l", "hip_l", "hip_r", "hip_r"])

    def ask(prompt):
        n, d = next(side), next(dists)
        w.q[n] = CK.hip_angle_at(d)
        cur["d"] = d

    def measure(prompt):
        cur["k"] = cur.get("k", 0) + 1
        return cur["d"] + (err if cur["k"] % 2 else -err)

    return CK.proc_zero(bus, c, ask, sleep, measure, say=quiet)


c = run_zero()
off = {n: c["motors"][n]["offset"] for n in ("hip_l", "hip_r")}
ok = all(abs(off[n] - truth[n]["offset"]) < 0.01 for n in off)
print("  %-4s zero: offsets %s (truth %s)" % ("ok" if ok else "FAIL", {n: round(v, 4) for n, v in off.items()},
                                              {n: truth[n]["offset"] for n in off}))
if not ok:
    fails.append("zero")
expect_error(lambda: run_zero(signs_ok=False), "hip_r sign wrong in calib")
expect_error(lambda: CK.hip_angle_at(60.0), "caliper 60 mm (shorter than the crouch)")
# ---- latency: fake bus with 0.7 + 0.6 ms -> round trip 1.3 ms
w, bus, sleep = rig(truth)
bus.port.d_cmd, bus.port.d_fb = 0.0007, 0.0006
lat = CK.proc_latency(bus, n=20, clock=bus.clock, spin=lambda: sleep(0.0001), say=quiet)
ok = all(abs(v[0] - 1.3) < 0.15 for v in lat.values())
print("  %-4s latency: %s ms (fake 1.3)" % ("ok" if ok else "FAIL", {n: round(v[0], 2) for n, v in lat.items()}))
if not ok:
    fails.append("latency")
print("CHECK PROCEDURES OK" if not fails else "FAILED: %s" % fails)
sys.exit(1 if fails else 0)
