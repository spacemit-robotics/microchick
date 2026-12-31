"""Measure control-loop scheduling and policy execution on K1 using simulated devices.

Run python3 tools/hardware/bench.py [--seconds 60] [--rt] [--gc-freeze].
The benchmark includes log flushing and byte-level protocol handling. It
excludes serial I/O and physics. IMU frames represent a stationary robot."""
import argparse
import gc
import os
import sys
import tempfile
import time

from microchick.control import onethread  # noqa: F401
import numpy as np

from microchick.paths import ROOT


from microchick.calibration import calib as CAL
from microchick.control import config as C
from microchick.control import controller as control
from microchick.drivers import dm_motor as dm
from microchick.simulation import fakehw
from microchick.drivers import ports
from microchick.policy import spec
from microchick.drivers.imu import Imu

PAD = dict(vx_axis=1, vx_sign=-1, wz_axis=3, wz_sign=-1, start=315, estop=304, deadman=310, h_up=307, h_down=308)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=60.0)
    ap.add_argument("--policy", default=os.path.join(ROOT, "models/v5/policy.npz"))
    ap.add_argument("--rt", action="store_true")
    ap.add_argument("--gc-freeze", action="store_true")
    a = ap.parse_args()
    print("python %s, numpy %s, %d CPUs, load %s" % (sys.version.split()[0], np.__version__, os.cpu_count(),
                                                      open("/proc/loadavg").read().split()[:3]))
    if a.rt:
        print("realtime:", ", ".join(ports.realtime(cpu=os.cpu_count() - 1)))
    clock = time.monotonic
    world = fakehw.StaticWorld()
    motors = [fakehw.FakeMotor(n, s, m, "hip" if n.startswith("hip") else "wheel") for n, s, m in C.MOTORS]
    fbus = fakehw.FakeCanBus(motors, world, clock, d_cmd=0.0005, d_fb=0.0005)
    fimu = fakehw.SimImu(world, clock, delay=0.0005)
    bus = dm.MotorBus(fbus, [dm.Motor(n, s, m) for n, s, m in C.MOTORS], clock=clock)
    link = fakehw.ImuLink(fimu)
    imu = Imu(transport=link, clock=clock)
    fake_t = [0.0]

    def timed_fn(f):
        def g(*args):
            s = time.perf_counter()
            r = f(*args)
            fake_t[0] += time.perf_counter() - s
            return r
        return g

    fbus.write, fbus.read_available, link.read = (
        timed_fn(fbus.write),
        timed_fn(fbus.read_available),
        timed_fn(link.read),
    )
    pad = fakehw.FakePad()
    c = CAL.load(path="/nonexistent")
    c["pad"].update(PAD)
    lines = []
    tmp = tempfile.TemporaryDirectory(prefix="chick-bench-")
    log = control.Logger(os.path.join(tmp.name, "bench.f32"))
    ctl = control.Controller(bus, imu, pad, spec.NpPolicy(a.policy), c, clock, log=log, say=lines.append)
    ctl.setup(sleep=time.sleep)
    frames = fimu._build_attitude_frames(0.0)          # standing still: same bytes every time
    fimu._build_attitude_frames = lambda now: frames
    if a.gc_freeze:
        gc.collect()
        gc.freeze()
    t0 = clock()
    script = [(t0 + 0.2, lambda: pad.press(PAD["start"])), (t0 + 1.5, lambda: pad.press(PAD["start"])),
              (t0 + 2.0, lambda: (pad.hold(PAD["deadman"]), pad.set_axis(PAD["vx_axis"], -0.5)))]
    comp = []
    gcev = []                                   # (start, duration, generation)
    gc_t0 = [0.0]

    def gc_cb(phase, info):
        if phase == "start":
            gc_t0[0] = time.perf_counter()
        else:
            gcev.append((gc_t0[0], time.perf_counter() - gc_t0[0], info["generation"]))

    gc.callbacks.append(gc_cb)
    tick = ctl.tick

    def timed(late=0.0):
        f0 = fake_t[0]
        s = time.perf_counter()
        tick(late)
        dt = time.perf_counter() - s
        comp.append((ctl.state, late, dt, ctl.pol_ms, dt - (fake_t[0] - f0), s))

    ctl.tick = timed

    def on_tick(ctl):
        now = clock()
        while script and script[0][0] <= now:
            script.pop(0)[1]()

    def rss():
        return int(open("/proc/self/statm").read().split()[1]) * os.sysconf("SC_PAGE_SIZE") / 2 ** 20
    rss0 = rss()
    control.run_loop(ctl, ports.sleep_until, t_end=t0 + a.seconds, on_tick=on_tick)
    rss1 = rss()
    found = gc.collect()
    ctl.request_stop("end of bench")
    control.run_loop(ctl, ports.sleep_until, t_end=clock() + 1.0)
    ctl.shutdown()
    log.close()
    tmp.cleanup()
    run = [x for x in comp if x[0] == control.RUN]
    late = np.array([x[1] for x in run]) * 1e3
    cpu = np.array([x[2] for x in run]) * 1e3
    own = np.array([x[4] for x in run]) * 1e3
    pol = np.array([x[3] for x in run if x[3] > 0])
    def pct(v):
        return "p50 %.2f  p99 %.2f  p99.9 %.2f  max %.2f ms" % tuple(
            np.percentile(v, [50, 99, 99.9]).tolist() + [v.max()]
        )

    print("RUN ticks %d (%.1f s at %d Hz)" % (len(run), len(run) / C.IO_HZ, C.IO_HZ))
    print("tick start late : " + pct(late))
    print("tick compute    : " + pct(cpu) + "   (budget %.1f ms)" % (1e3 / C.IO_HZ))
    print("  without fakes : " + pct(own))
    print("policy          : " + pct(pol))
    print("ticks > 7.5 ms late: %d; > %.0f ms (RUN trip): %d" % ((late > 7.5).sum(), C.LATE_TRIP_S * 1e3,
                                                                 (late > C.LATE_TRIP_S * 1e3).sum()))
    print("trips:", ctl.trips or "none", "| motor commands seen by the fake motors:", [m.n_cmd for m in motors])
    gens = np.array([g for _, _, g in gcev]) if gcev else np.zeros(0)
    durs = np.array([d for _, d, _ in gcev]) * 1e3 if gcev else np.zeros(0)
    print("cyclic garbage after the loop: %d objects; RSS %.1f -> %.1f MiB during the loop (bench keeps per-tick stats)"
          % (found, rss0, rss1))
    print("GC runs: %s; longest %.2f ms" % ({int(g): int((gens == g).sum()) for g in set(gens.tolist())},
                                           durs.max() if len(durs) else 0.0))
    for x in sorted(comp, key=lambda x: -x[2])[:5]:
        st, ln = x[5], x[2]
        hit = [(round(d * 1e3, 2), g) for t, d, g in gcev if t < st + ln and t + d > st]
        print("  slow tick %.2f ms in %s, GC inside: %s" % (ln * 1e3, x[0], hit or "none"))
    for line in lines:
        if "->" in line or "refused" in line:
            print("  ", line.strip())


if __name__ == "__main__":
    main()
