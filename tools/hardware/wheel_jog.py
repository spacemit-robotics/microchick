"""Wheel jog on the propped robot (wheels in the air): one wheel at a time, forward then backward at a slow speed,
to see
the drive direction under power. Only the wheel under test is enabled; the hips stay off.
  wheel_jog.py [SPEED rad/s = 4.0] [SECONDS = 1.5]
Velocity mode of the MIT frame: kp = 0, tau = kd * (speed - dq), kd = 0.05 -> at most 0.2 N m at 4 rad/s (a finger
stops the wheel). Aborts when a wheel runs faster than 3x the commanded speed or leaves the enabled state; every exit
path disables all motors. Speeds printed in the model frame (calib sign applied): forward = positive."""
import signal
import sys
import time

from microchick.control import onethread  # noqa: F401
import numpy as np
from microchick.calibration import calib as CAL
from microchick.control import config as C
from microchick.drivers import dm_motor as dm
from microchick.drivers import ports
SPEED = float(sys.argv[1]) if len(sys.argv) > 1 else 4.0
SECS = float(sys.argv[2]) if len(sys.argv) > 2 else 1.5
KD = 0.05
assert 0.5 <= SPEED <= 8.0 and 0.5 <= SECS <= 5.0, "speed 0.5..8 rad/s, seconds 0.5..5"
for s in (signal.SIGHUP, signal.SIGTERM):
    signal.signal(s, lambda *a: sys.exit("signal"))
c = CAL.load(CAL.PATH)
assert not CAL.missing(c), CAL.missing(c)
bus = dm.MotorBus(ports.SerialPort(c["ports"]["can"]), [dm.Motor(n, s, m) for n, s, m in C.MOTORS])
M = {m.name: m for m in bus.motors}
bus.read_limits()

def run(m, sign, speed, secs):
    """Command `speed` (model frame) for secs at 200 Hz; -> model-frame speeds and torques of the second half."""
    t0 = time.monotonic()
    k = 0
    v, tq = [], []
    while time.monotonic() - t0 < secs:
        bus.mit(m, 0.0, sign * speed, 0.0, KD, 0.0)
        k += 1
        bus.poll()
        if time.monotonic() - t0 > 0.1 and m.state != 1:
            raise RuntimeError("%s left the enabled state: %s" % (m.name, dm.STATE.get(m.state, m.state)))
        if abs(m.dq) > 3 * SPEED + 2:
            raise RuntimeError("%s runs at %.1f rad/s, commanded %.1f - stop" % (m.name, sign * m.dq, speed))
        if time.monotonic() - t0 > secs / 2:
            v.append(sign * m.dq)
            tq.append(sign * m.tau)
        time.sleep(max(0.0, t0 + k * 0.005 - time.monotonic()))
    return float(np.mean(v)), float(np.max(np.abs(tq)))

ok = True
try:
    for name in ("wheel_l", "wheel_r"):
        m, sign = M[name], float(c["motors"][name]["sign"])
        bus.clear_error(m)
        time.sleep(0.02)
        bus.enable(m)                      # frames follow at once: the motor's own comm timeout is 50 ms
        run(m, sign, 0.0, 0.2)
        vf, tf = run(m, sign, +SPEED, SECS)
        run(m, sign, 0.0, 0.4)
        vb, tb = run(m, sign, -SPEED, SECS)
        run(m, sign, 0.0, 0.3)
        bus.disable(m)
        time.sleep(0.05)
        good = vf > 0.3 * SPEED and vb < -0.3 * SPEED
        ok = ok and good
        print(
            "%s: forward %+.2f rad/s (cmd %+.1f, |tau| max %.3f)  backward %+.2f rad/s (cmd %+.1f, "
            "|tau| max %.3f)  T rotor %s  %s"
            % (name, vf, SPEED, tf, vb, -SPEED, tb, m.t_rotor, "OK" if good else "WRONG"),
            flush=True,
        )
        time.sleep(0.5)
finally:
    for m in bus.motors:  # clear first: a motor in an error state ignores the disable frame
        bus.clear_error(m)
        time.sleep(0.01)
        bus.disable(m)
        time.sleep(0.02)
    getattr(bus.port, "flush", lambda: None)()
    time.sleep(0.05)
print("WHEEL JOG OK" if ok else "WHEEL JOG: direction or speed wrong")
