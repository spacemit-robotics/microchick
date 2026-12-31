"""Is the wheel drive's reported speed measured or computed? Robot held up, wheels in the air, hips off.
  wheel_pinch.py [AMP 0.02] [SECS 10] [--read] [--free | --pinched] [--left | --right] [--wait S]
      --read: only the registers; --free / --pinched: only that case; --left / --right: only that wheel;
      --wait: seconds before each sweep (default 5)
First (read-only, nothing enabled): the drives' own model registers (inertia, damping, loop gains) of all four motors.
Then per wheel, two torque sweeps of +-AMP N m, 2 -> 40 Hz in SECS, pure torque (kp = kd = 0), 500 Hz:
  free     nobody touches the wheel: reported speed should equal the speed of the reported angle (control case);
  pinched  the wheel is held still by hand (0.02 N m = 0.6 N at the tyre): the angle barely moves. A measured speed
           stays near zero with it; a speed computed from the current keeps swinging as if the wheel were free.
Only the wheel under test is enabled. Stops when a pinched wheel turns more than 2 rad (slipped out of the hand), a
wheel passes 150 rad/s or leaves the enabled state; every exit path disables all motors. Model frame (calib sign
applied). Rows -> state/calib-logs/wheel-pinch-<time>.csv. Written: on the ground the H3510 reports 2.7x
(6 Hz) .. 12x (20 Hz) the speed its own angle shows, in the air it is right (sweep)."""
import math
import os
import signal
import sys
import time

import numpy as np

PERIOD = 0.002
F0, F1 = 2.0, 40.0
REGS = (
    (11, "damping N m s/rad"),
    (12, "inertia kg m2"),
    (24, "current loop bandwidth"),
    (25, "speed loop kp"),
    (26, "speed loop ki"),
    (32, "speed filter bandwidth"),
)
BANDS = ((2, 5), (5, 10), (10, 20), (20, 40))
COLS = ("wheel", "pinched", "t", "tau_cmd", "q", "dq", "tau_fb", "state")


class Stop(Exception):
    pass


def sweep(bus, m, sign, amp, secs, pinched, clock=time.monotonic, sleep=time.sleep):
    """-> rows (t, tau_cmd, angle, reported speed, reported torque, state), model frame"""
    rows, t0, k, qu, ql = [], clock(), 0, 0.0, None
    kk = math.log(F1 / F0) / secs
    try:
        while True:
            t = clock() - t0
            if t >= secs + 0.3:
                break
            ts = t - 0.3  # 0.3 s at zero torque first
            tau = (
                amp * math.cos(2 * math.pi * F0 * (math.exp(kk * ts) - 1) / kk) * min(1.0, ts / 0.2) if ts > 0 else 0.0
            )
            bus.mit(m, 0.0, 0.0, 0.0, 0.0, sign * tau)
            k += 1
            sleep(max(0.0, t0 + k * PERIOD - clock()))
            bus.poll()
            q = sign * m.q
            if ql is not None:
                qu += (q - ql + m.pmax) % (2 * m.pmax) - m.pmax  # angle, not wrapped
            ql = q
            rows.append((t, tau, qu, sign * m.dq, sign * m.tau, m.state if m.state is not None else -1))
            if t > 0.1 and m.state != 1:
                raise Stop("%s left the enabled state (%s)" % (m.name, m.state))
            if pinched and abs(qu) > 2.0:
                raise Stop("%s turned %.1f rad: slipped out of the hand" % (m.name, qu))
            if abs(m.dq) > 150.0:
                raise Stop("%s reports %.0f rad/s" % (m.name, sign * m.dq))
    finally:
        t1, k = clock(), 0
        while clock() - t1 < 0.4:  # brake
            bus.mit(m, 0.0, 0.0, 0.0, 0.005, 0.0)
            k += 1
            sleep(max(0.0, t1 + k * PERIOD - clock()))
            bus.poll()
    return np.array(rows, float)


def analyse(R):
    """per band: speed per N m by the angle and by the drive's report (part that follows the torque command), rad/s
    per N m"""
    t, u, q, dq = R[:, 0], R[:, 1], R[:, 2], R[:, 3]
    n = len(t)
    dt = (t[-1] - t[0]) / (n - 1)
    w = np.hanning(n)
    f = np.fft.rfftfreq(n, dt)
    U = np.fft.rfft((u - u.mean()) * w)
    Q = np.fft.rfft((q - np.polyval(np.polyfit(t, q, 1), t)) * w) * 2j * np.pi * f    # speed of the angle
    D = np.fft.rfft((dq - dq.mean()) * w)
    out = []
    for lo, hi in BANDS:
        b = (f >= lo) & (f < hi)
        p = (np.abs(U[b]) ** 2).sum()
        out.append((abs((np.conj(U[b]) * Q[b]).sum() / p), abs((np.conj(U[b]) * D[b]).sum() / p)))
    return out, float(np.ptp(q))


def show(name, pinched, R):
    a, span = analyse(R)
    print(
        "%s %-7s angle moved over %.3f rad | speed per N m, by the angle / as reported: %s"
        % (
            name,
            "pinched" if pinched else "free",
            span,
            ", ".join(
                "%d-%d Hz %5.0f / %5.0f (x%.1f)" % (lo, hi, x, y, y / max(x, 1e-9))
                for (lo, hi), (x, y) in zip(BANDS, a)
            ),
        ),
        flush=True,
    )
    return a


def read_model(bus, sleep=time.sleep):
    for m in bus.motors:
        vals = []
        for rid, what in REGS:
            try:
                vals.append("%s %.4g" % (what, bus.read_reg(m, rid, timeout=0.15, sleep=sleep)))
            except TimeoutError:
                vals.append("%s -" % what)
        print("%-8s %s" % (m.name, ", ".join(vals)), flush=True)


def main():
    from microchick.control import onethread  # noqa: F401
    from microchick.paths import STATE
    from microchick.calibration import calib as CAL
    from microchick.control import config as C
    from microchick.drivers import dm_motor as dm
    from microchick.drivers import ports
    av = [x for i, x in enumerate(sys.argv[1:]) if not x.startswith("--") and sys.argv[i] != "--wait"]
    amp = float(av[0]) if len(av) > 0 else 0.02
    secs = float(av[1]) if len(av) > 1 else 10.0
    assert 0.005 <= amp <= 0.04 and 4.0 <= secs <= 20.0, "AMP 0.005..0.04 N m, SECS 4..20"
    for s in (signal.SIGHUP, signal.SIGTERM):
        signal.signal(s, lambda *a: sys.exit("signal"))
    c = CAL.load(CAL.PATH)
    assert not CAL.missing(c), CAL.missing(c)
    bus = dm.MotorBus(ports.SerialPort(c["ports"]["can"]), [dm.Motor(n, s, m) for n, s, m in C.MOTORS])
    M = {m.name: m for m in bus.motors}
    bus.read_limits()
    print("drive registers (read only):")
    read_model(bus)
    if "--read" in sys.argv:
        return
    out_dir = os.path.join(STATE, "calib-logs")
    os.makedirs(out_dir, exist_ok=True)
    path = os.path.join(out_dir, "wheel-pinch-%s.csv" % time.strftime("%Y%m%d-%H%M%S"))
    allrows = []
    try:
        wait = float(sys.argv[sys.argv.index("--wait") + 1]) if "--wait" in sys.argv else 5.0
        for wi, name in enumerate(("wheel_l", "wheel_r")):
            if ("--left" in sys.argv and wi == 1) or ("--right" in sys.argv and wi == 0):
                continue
            m, sign = M[name], float(c["motors"][name]["sign"])
            for pinched in (0, 1):
                if ("--free" in sys.argv and pinched) or ("--pinched" in sys.argv and not pinched):
                    continue
                print(
                    ">>> %s: %s. Starts in %.0f s ..."
                    % (
                        name,
                        "PINCH this wheel firmly now and keep holding"
                        if pinched
                        else "hands OFF this wheel, it will swing back and forth",
                        wait,
                    ),
                    flush=True,
                )
                time.sleep(wait)
                print(">>> %s: running %.0f s" % (name, secs), flush=True)
                bus.clear_error(m)
                time.sleep(0.02)
                bus.enable(m)                  # frames follow at once: the motor's own comm timeout is 50 ms
                try:
                    R = sweep(bus, m, sign, amp, secs, pinched)
                except Stop as e:
                    print("%s: stopped - %s" % (name, e), flush=True)
                    raise
                finally:
                    bus.disable(m)
                    time.sleep(0.05)
                allrows.append(np.c_[np.full(len(R), wi), np.full(len(R), pinched), R])
                show(name, pinched, R)
        print(">>> done, you can let go", flush=True)
    finally:
        for m in bus.motors:  # clear first: a motor in an error state ignores the disable frame
            bus.clear_error(m)
            time.sleep(0.01)
            bus.disable(m)
            time.sleep(0.02)
        getattr(bus.port, "flush", lambda: None)()
        if allrows:
            np.savetxt(path, np.concatenate(allrows), delimiter=",", header=",".join(COLS), comments="", fmt="%.6g")
            print("rows:", path)


if __name__ == "__main__":
    main()
