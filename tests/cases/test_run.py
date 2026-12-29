"""src/microchick/control/run.py end to end on the simulator: calib file -> devices -> setup -> START / START -> drive -> SIGINT
(Ctrl-C) -> damp -> motors off -> log files. Checks the log can be read back and matches what happened."""
import json
import os
import signal
import sys
import tempfile

import numpy as np


from microchick.calibration import calib as CAL
from microchick.control import config as C
from microchick.control import controller as control
from microchick.drivers import dm_motor as dm
from microchick.simulation import checks as T
from microchick.simulation.fakehw import FakePad, ImuLink
from microchick.drivers.imu import Imu
from microchick.simulation.backend import Sim
from sim_runner import run_simulated

tmp = tempfile.mkdtemp(prefix="chick-run-")
c = T.calib_from(T.TRUTH)
c["ports"].update(can="sim", imu="sim")
for step in CAL.STEPS:
    CAL.mark(c, step)
CAL.save(c, os.path.join(tmp, "calib.json"))
sim = Sim(build="skeleton", truth=T.TRUTH)
pad = FakePad()
script = [(0.3, lambda: pad.press(T.PAD["start"])), (1.6, lambda: pad.press(T.PAD["start"])),
          (1.7, sim.release), (3.0, lambda: (pad.hold(T.PAD["deadman"]), pad.set_axis(T.PAD["vx_axis"], -1.0))),
          (6.0, lambda: os.kill(os.getpid(), signal.SIGINT))]


def sleep_until(t):
    sim.advance_to(t)
    while script and script[0][0] <= sim.clock():
        script.pop(0)[1]()


def devices(c):
    bus = dm.MotorBus(sim.bus, [dm.Motor(n, s, m) for n, s, m in C.MOTORS], clock=sim.clock)
    imu = Imu(transport=ImuLink(sim.imu), R_mount=c["imu"]["R_mount"], quat_conj=c["imu"]["quat_conj"], clock=sim.clock)
    return bus, imu, pad, sim.clock, sleep_until, lambda dt: sim.advance_to(sim.clock() + dt)


ctl, base = run_simulated(["--calib", os.path.join(tmp, "calib.json"), "--log-dir", tmp, "--no-rt"], devices=devices)
sim.advance_to(sim.clock() + 0.01)                # frames still on their way to the fake motors
meta = json.load(open(base + ".json"))
L = np.fromfile(base + ".f32", np.float32).reshape(-1, len(meta["columns"]))
txt = open(base + ".txt").read()
st = L[:, meta["columns"].index("state")]
vx = L[:, meta["columns"].index("vx")]
# the log file: the same bytes as all rows converted at once, every row converted when it is written (200 at once = 4.4 ms on the K1)
rows = [[float(x) if k % 3 else x for k, x in enumerate(np.random.default_rng(n).normal(size=60) * 10.0 ** (n % 7 - 3))] for n in range(450)]
rows[7][5], rows[8][6] = float("nan"), 3
lg, n_buf = control.Logger(os.path.join(tmp, "log.f32")), []
for x in rows:
    lg.write(x)
    n_buf.append(len(lg.buf))
size = os.path.getsize(os.path.join(tmp, "log.f32"))
lg.close()
log_ok = open(os.path.join(tmp, "log.f32"), "rb").read() == np.asarray(rows, np.float32).tobytes()
by_row = n_buf[:200] == [240 * (k + 1) for k in range(199)] + [0] and not lg.rows and size == 400 * 240
fails = []
for ok, what in ((log_ok, "Logger: 450 rows read back as written"), (by_row, "Logger: a row is converted when it is written, the file grows every 200 rows"),
                 (ctl.trips and ctl.trips[0][1] == "Ctrl-C" and len(ctl.trips) == 1, "only trip = Ctrl-C: %s" % ctl.trips),
                 (not any(m.enabled for m in sim.bus.motors.values()), "motors off at the end"),
                 (ctl.finished and ctl.state == control.IDLE, "finished in IDLE"),
                 (meta["columns"] == control.COLUMNS and len(L) > 1000, "log %d rows x %d columns" % L.shape),
                 ((st == 2).sum() > 800 and abs(vx[st == 2].max() - C.VX_LIM) < 1e-6, "RUN rows %d, max vx cmd %.2f" % ((st == 2).sum(), vx.max())),
                 ("-> RUN" in txt and "-> DAMP (Ctrl-C)" in txt and "trips:" in txt, "event text file")):
    if what:
        print("  %-4s %s" % ("ok" if ok else "FAIL", what))
        if not ok:
            fails.append(what)
if not fails:
    import shutil
    shutil.rmtree(tmp)
print("RUN.PY OK" if not fails else "FAILED %s (logs in %s)" % (fails, tmp))
sys.exit(1 if fails else 0)
