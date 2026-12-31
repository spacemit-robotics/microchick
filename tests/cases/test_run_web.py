"""src/microchick/control/run.py on the simulator with the web pad as the gamepad: the hub's datagrams (what the
server sends for a
page) drive START / START / forward; then the page goes silent: the command returns to zero after STALE_S and the
controller trips "gamepad lost" after LOST_S (damp, motors off). The status / event lines for the page are checked on
the status port."""
import json
import os
import signal
import socket
import sys
import tempfile

import numpy as np


from microchick.calibration import calib as CAL
from microchick.control import config as C
from microchick.control import controller as control
from microchick.drivers import dm_motor as dm
from microchick.simulation import checks as T
from microchick.teleop import webpad as W
from microchick.simulation.fakehw import ImuLink
from microchick.drivers.imu import Imu
from microchick.simulation.backend import Sim
from sim_runner import run_simulated

CMD, STATUS = 47821, 47822
tmp = tempfile.mkdtemp(prefix="chick-run-web-")
c = T.calib_from(T.TRUTH)
c["ports"].update(can="sim", imu="sim", pad="web")
c["pad"] = dict(W.PADMAP)
for step in CAL.STEPS:
    CAL.mark(c, step)
CAL.save(c, os.path.join(tmp, "calib.json"))
sim = Sim(build="skeleton", truth=T.TRUTH)
hub = W.Hub(CMD)                                    # the server's half, without HTTP
listen = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
listen.bind(("127.0.0.1", STATUS))
listen.setblocking(False)
page = {"on": True}
T_SILENT = 6.0


def press(k):
    hub.counts[k] += 1
    hub.forward(True, ev=k)


def stick(vx, wz, dm):
    hub.last = (vx, wz, dm)


script = [(0.3, lambda: press("start")), (1.6, lambda: press("start")), (1.7, sim.release),
          (3.0, lambda: stick(1.0, 0.0, 1)), (T_SILENT, lambda: page.update(on=False)),
          (10.0, lambda: os.kill(os.getpid(), signal.SIGINT))]
tick = [0]


def sleep_until(t):
    sim.advance_to(t)
    while script and script[0][0] <= sim.clock():
        script.pop(0)[1]()
    tick[0] += 1
    if page["on"] and tick[0] % 6 == 0:             # the page's 30 packets / s
        hub.forward(True)


def devices(c):
    bus = dm.MotorBus(sim.bus, [dm.Motor(n, s, m) for n, s, m in C.MOTORS], clock=sim.clock)
    imu = Imu(transport=ImuLink(sim.imu), R_mount=c["imu"]["R_mount"], quat_conj=c["imu"]["quat_conj"], clock=sim.clock)
    pad = W.WebPad(spawn=False, cmd_port=CMD, status_port=STATUS, clock=sim.clock)
    return bus, imu, pad, sim.clock, sleep_until, lambda dt: sim.advance_to(sim.clock() + dt)


ctl, base = run_simulated(["--calib", os.path.join(tmp, "calib.json"), "--log-dir", tmp, "--no-rt"], devices=devices)
sim.advance_to(sim.clock() + 0.01)
meta = json.load(open(base + ".json"))
L = np.fromfile(base + ".f32", np.float32).reshape(-1, len(meta["columns"]))
def col(n):
    return L[:, meta["columns"].index(n)]
t, st, vx = col("t"), col("state"), col("vx")
status, lines = [], []
while True:
    try:
        m = json.loads(listen.recv(4096))
    except BlockingIOError:
        break
    (status if m.get("t") == "s" else lines).append(m)
run_rows = st == 2
t_run_end = t[run_rows].max() if run_rows.any() else 0.0
after = run_rows & (t > T_SILENT + W.STALE_S + C.VX_LIM / C.VX_ACC + 0.1)
fails = []
for ok, what in (
    (
        run_rows.sum() > 800 and abs(vx[run_rows].max() - C.VX_LIM) < 1e-6,
        "web START / START / stick: RUN rows %d, max vx cmd %.2f"
        % (run_rows.sum(), vx[run_rows].max() if run_rows.any() else -1),
    ),
    (
        after.any() and np.abs(vx[after]).max() < 1e-6,
        "page silent: command back to zero within %.1f s (%d rows after)"
        % (W.STALE_S + C.VX_LIM / C.VX_ACC + 0.1, after.sum()),
    ),
    (len(ctl.trips) >= 1 and ctl.trips[0][1] == "gamepad lost", "first trip = gamepad lost: %s" % ctl.trips),
    (
        abs(t_run_end - (T_SILENT + W.LOST_S)) < 0.15,
        "RUN ended %.2f s after the last packet (LOST_S %.1f)" % (t_run_end - T_SILENT, W.LOST_S),
    ),
    (not any(m.enabled for m in sim.bus.motors.values()) and ctl.state == control.IDLE, "motors off, IDLE at the end"),
    (
        len(status) > 50
        and {m["state"] for m in status} >= {"IDLE", "HOLD", "RUN"}
        and status[-1]["lost"] is True
        and all(m["tilt"] is not None and m["tilt"] < 30 for m in status if m["state"] == "RUN"),
        "page status: %d packets, states %s, tilt in RUN below 30 deg"
        % (len(status), sorted({m["state"] for m in status})),
    ),
    (
        any("-> RUN" in m["line"] for m in lines)
        and any("gamepad lost" in m["line"] for m in lines)
        and not any("cmd " in m["line"] and "late>" in m["line"] for m in lines),
        "page gets the event lines (%d), not the 2 s status line" % len(lines),
    ),
):
    print("  %-4s %s" % ("ok" if ok else "FAIL", what))
    if not ok:
        fails.append(what)
if not fails:
    import shutil
    shutil.rmtree(tmp)
print("RUN.PY + WEB PAD OK" if not fails else "FAILED %s (logs in %s)" % (fails, tmp))
sys.exit(1 if fails else 0)
