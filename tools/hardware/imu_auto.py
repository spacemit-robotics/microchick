"""microchick-check imu without a keyboard: waits for the two poses by watching the accelerometer.
pose 1 = IMU plane within 8 deg of level, pose 2 = tilted 30-60 deg; each must be still for 1.5 s."""
import time
import math

from microchick.control import onethread  # noqa: F401
import numpy as np
from microchick.calibration import check as CK
from microchick.drivers.imu import Imu
CAL = CK.CAL
c = CAL.load(CAL.PATH)
imu = Imu(port=c["ports"]["imu"])
def tilt():
    imu.poll()
    a = imu.dev._data.accel
    if a is None:
        return None
    a = np.asarray(a, float)
    return math.degrees(math.acos(min(1.0, abs(a[2]) / np.linalg.norm(a))))


def wait(lo, hi, tag, limit=240.0):
    t0 = time.monotonic()
    hist = []
    last_say = 0
    while time.monotonic() - t0 < limit:
        time.sleep(0.02)
        t = tilt()
        if t is None:
            continue
        hist.append(t)
        hist = hist[-75:]
        ok = lo <= t <= hi and len(hist) == 75 and max(hist) - min(hist) < 1.5
        if time.monotonic() - last_say > 1.0:
            print("  %s: tilt %.1f deg%s" % (tag, t, "  (in range, steady)" if ok else ""), flush=True)
            last_say = time.monotonic()
        if ok:
            print("%s: HOLD - capturing at %.1f deg" % (tag, t), flush=True)
            return
    raise SystemExit("%s: pose not reached within %d s" % (tag, limit))
n = [0]
def ask(prompt):
    n[0] += 1
    wait(0.0, 8.0, "POSE1 upright") if n[0] == 1 else wait(30.0, 60.0, "POSE2 nose down")
c = CK.proc_imu(imu, c, ask, time.sleep)
print("POSE2 captured", flush=True)
CAL.save(c, CAL.PATH)
print("saved; missing: %s" % (CAL.missing(c) or "nothing"), flush=True)
