"""Damiao TIMEOUT register: measure its unit by a drop-out test, apply a value to all motors, verify.
  measure NAME VALUE   write VALUE (not saved), enable with zero-torque MIT frames, go silent for growing gaps,
                       find the gap at which the motor leaves the enabled state; restores the old value.
  apply VALUE          write + save VALUE on all four motors (all must be disabled).
  verify LO_MS HI_MS   every motor: must survive a LO_MS gap and drop within HI_MS.
Zero torque only (kp = kd = tau = 0). Every exit path disables all motors."""
import os
import sys
import time
import struct
import signal

from microchick.control import onethread  # noqa: F401
from microchick.drivers import dm_motor as dm
from microchick.drivers import ports
from microchick.control import config as C
PORT = os.environ["MICROCHICK_CAN"]
for s in (signal.SIGHUP, signal.SIGTERM):
    signal.signal(s, lambda *a: sys.exit("signal"))
bus = dm.MotorBus(ports.SerialPort(PORT), [dm.Motor(n, s, m) for n, s, m in C.MOTORS])
M = {m.name: m for m in bus.motors}
def state(m, wait=0.03):
    m.state = None
    bus.refresh(m)
    t = time.monotonic() + wait
    while time.monotonic() < t:
        bus.poll()
        time.sleep(0.001)
    return m.state
def write(m, rid, val):
    bus._send(0x7FF, bytes([m.slave_id & 0xFF, m.slave_id >> 8, 0x55, rid]) + struct.pack("<I", val))
    time.sleep(0.05)
    bus.poll()
    got = bus.read_reg(m, rid)
    assert got == val, "%s: wrote %d, read back %s" % (m.name, val, got)
def off(m):
    bus.clear_error(m)
    time.sleep(0.01)
    bus.disable(m)
    time.sleep(0.02)


def hold(m, secs):
    """Zero-torque MIT frames at 200 Hz; returns the time of the last frame. Aborts if the motor moves fast."""
    t0 = time.monotonic()
    k = 0
    last = t0
    while True:
        now = time.monotonic()
        if now - t0 >= secs:
            return last
        bus.mit(m, 0.0, 0.0, 0.0, 0.0, 0.0)
        last = time.monotonic()
        k += 1
        bus.poll()
        if abs(m.dq) > 6.0:
            raise RuntimeError("%s moves at %.1f rad/s under zero torque - stop" % (m.name, m.dq))
        time.sleep(max(0.0, t0 + k * 0.005 - time.monotonic()))
def gap_test(m, gap):
    """Enable, hold, stay silent for gap seconds, ask the state. True = dropped."""
    st = state(m)
    if st != 0:
        off(m)
        st = state(m)
    assert st == 0, "%s: state %s before enabling" % (m.name, st)
    bus.enable(m)
    time.sleep(0.02)
    last = hold(m, 0.3)
    bus.poll()
    st_on = m.state
    if st_on != 1:
        off(m)
        raise RuntimeError("%s: state %s while frames were flowing" % (m.name, dm.STATE.get(st_on, st_on)))
    time.sleep(max(0.0, last + gap - time.monotonic()))
    st = state(m)
    real = time.monotonic() - last
    off(m)
    print("    gap %7.1f ms (real %7.1f) -> %s" % (gap * 1e3, real * 1e3, dm.STATE.get(st, st)), flush=True)
    return st != 1
def measure(m, val):
    old = bus.read_reg(m, dm.RID_TIMEOUT)
    print("%s: TIMEOUT was %d, test value %d (not saved)" % (m.name, old, val), flush=True)
    assert state(m) == 0, "not disabled"
    write(m, dm.RID_TIMEOUT, val)
    lo, hi = 0.0, None
    try:
        for g in (0.005, 0.010, 0.020, 0.035, 0.050, 0.075, 0.100, 0.150, 0.200, 0.300, 0.500, 0.750, 1.0, 1.5, 2.5):
            if gap_test(m, g):
                hi = g
                break
            lo = g
        if hi is None:
            print("  no drop-out up to 2.5 s")
            return None
        for _ in range(5):
            mid = 0.5 * (lo + hi)
            if gap_test(m, mid):
                hi = mid
            else:
                lo = mid
        print(
            "  %s value %d: drops between %.1f and %.1f ms -> %.1f us per count"
            % (m.name, val, lo * 1e3, hi * 1e3, 0.5 * (lo + hi) / val * 1e6)
        )
        return 0.5 * (lo + hi)
    finally:
        off(m)
        write(m, dm.RID_TIMEOUT, old)
        print("  restored TIMEOUT %d, state %s" % (old, dm.STATE.get(state(m))), flush=True)
def apply(val):
    for m in bus.motors:
        assert state(m) == 0, "%s not disabled" % m.name
    for m in bus.motors:
        write(m, dm.RID_TIMEOUT, val)
        bus.disable(m)
        time.sleep(0.1)
        bus._send(0x7FF, bytes([m.slave_id & 0xFF, m.slave_id >> 8, 0xAA, 0, 0, 0, 0, 0]))
        time.sleep(0.6)
        bus.poll()
        print(
            "%s: TIMEOUT %d written + saved, reads back %d, state %s"
            % (m.name, val, bus.read_reg(m, dm.RID_TIMEOUT), dm.STATE.get(state(m))),
            flush=True,
        )


def verify(lo, hi):
    ok = True
    for m in bus.motors:
        print("%s (TIMEOUT %d):" % (m.name, bus.read_reg(m, dm.RID_TIMEOUT)), flush=True)
        a = gap_test(m, lo)
        b = gap_test(m, hi)
        good = (not a) and b
        ok &= good
        print(
            "    %s" % ("ok: survives %.0f ms, drops by %.0f ms" % (lo * 1e3, hi * 1e3) if good else "NOT AS EXPECTED"),
            flush=True,
        )
    print("VERIFY", "PASSED" if ok else "FAILED")
try:
    bus.read_limits()
    cmd = sys.argv[1]
    if cmd == "measure":
        measure(M[sys.argv[2]], int(sys.argv[3]))
    elif cmd == "apply":
        apply(int(sys.argv[2]))
    elif cmd == "verify":
        verify(float(sys.argv[2]) / 1e3, float(sys.argv[3]) / 1e3)
finally:
    for m in bus.motors:
        try:
            off(m)
        except Exception as e:
            print("disable failed:", m.name, e)
    time.sleep(0.05)
    print("end: " + "  ".join("%s %s" % (m.name, dm.STATE.get(state(m), m.state)) for m in bus.motors), flush=True)
