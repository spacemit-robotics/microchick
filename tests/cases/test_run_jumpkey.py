"""src/microchick/control/run.py --jump-key on the simulator with the web pad: the page's jump button (the hub's
datagram for it)
while the stick drives forward -> the robot goes down, jumps, lands and drives on; the page's status carries the
key's state (jk 0 ready / 1 going down / 2 jumping). A second press during the jump and a press without the option
do nothing."""
import json
import os
import signal
import socket
import sys
import tempfile

import numpy as np


from microchick.calibration import calib as CAL
from microchick.control import config as C
from microchick.drivers import dm_motor as dm
from microchick.simulation import checks as T
from microchick.teleop import webpad as W
from microchick.simulation.fakehw import ImuLink
from microchick.drivers.imu import Imu
from microchick.simulation.backend import Sim
from sim_runner import run_simulated

T_JUMP, T_END, KP = 4.0, 9.0, 10.0


def one(opts, cmd_port, status_port):
    tmp = tempfile.mkdtemp(prefix="chick-run-jumpkey-")
    c = T.calib_from(T.TRUTH)
    c["ports"].update(can="sim", imu="sim", pad="web")
    c["pad"] = dict(W.PADMAP)
    for step in CAL.STEPS:
        CAL.mark(c, step)
    CAL.save(c, os.path.join(tmp, "calib.json"))
    sim = Sim(build="skeleton", truth=T.TRUTH)
    hub = W.Hub(cmd_port)                               # the server's half, without HTTP
    listen = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    listen.bind(("127.0.0.1", status_port))
    listen.setblocking(False)

    def press(k):
        hub.counts[k] += 1
        hub.forward(True, ev=k)

    def stick(vx, wz, dm_):
        hub.last = (vx, wz, dm_)

    script = [
        (0.3, lambda: press("start")),
        (1.6, lambda: press("start")),
        (1.7, sim.release),
        (T_JUMP - 1.5, lambda: stick(0.5, 0.0, 1)),
        (T_JUMP, lambda: press("jump")),
        (T_JUMP + 1.2, lambda: press("jump")),
        (T_END, lambda: os.kill(os.getpid(), signal.SIGINT)),
    ]
    tick = [0]

    def sleep_until(t):
        sim.advance_to(t)
        while script and script[0][0] <= sim.clock():
            script.pop(0)[1]()
        tick[0] += 1
        if tick[0] % 6 == 0:                            # the page's 30 packets / s
            hub.forward(True)

    def devices(c):
        bus = dm.MotorBus(sim.bus, [dm.Motor(n, s, m) for n, s, m in C.MOTORS], clock=sim.clock)
        imu = Imu(
            transport=ImuLink(sim.imu), R_mount=c["imu"]["R_mount"], quat_conj=c["imu"]["quat_conj"], clock=sim.clock
        )
        pad = W.WebPad(spawn=False, cmd_port=cmd_port, status_port=status_port, clock=sim.clock)
        return bus, imu, pad, sim.clock, sleep_until, lambda dt: sim.advance_to(sim.clock() + dt)

    ctl, base = run_simulated(
        ["--calib", os.path.join(tmp, "calib.json"), "--log-dir", tmp, "--no-rt"] + opts, devices=devices
    )
    sim.advance_to(sim.clock() + 0.01)
    meta = json.load(open(base + ".json"))
    L = np.fromfile(base + ".f32", np.float32).reshape(-1, len(meta["columns"]))
    status, lines = [], []
    while True:
        try:
            m = json.loads(listen.recv(4096))
        except BlockingIOError:
            break
        (status if m.get("t") == "s" else lines).append(m)
    listen.close()
    return dict(ctl=ctl, sim=sim, meta=meta, L=L, status=status, lines=[m["line"] for m in lines], tmp=tmp,
                col=lambda n: L[:, meta["columns"].index(n)])


fails = []
q = one(["--jump-key", "%g" % KP], 47831, 47832)
run_rows = q["col"]("state") == 2
ph = q["col"]("jump")[run_rows]
t = q["col"]("t")[run_rows]
vx = q["col"]("vx")[run_rows]
pushes = int(((ph[1:] == 1) & (ph[:-1] != 1)).sum())
t_push = t[np.argmax(ph == 1)] if (ph == 1).any() else -1.0
jk = [m.get("jk") for m in q["status"] if m["state"] == "RUN"]
t_first = t[0] if len(t) else 0.0
checks = [
    (q["meta"].get("jump_key") == KP, "the option is in the log's meta: jump_key %s" % q["meta"].get("jump_key")),
    (
        pushes == 1 and {1, 2, 3, 4, 5, 6, 7} <= set(ph.astype(int)),
        "one jump for two presses, all phases: %d push(es), phases %s"
        % (pushes, "".join(str(int(x)) for x in sorted(set(ph)))),
    ),
    (
        any("jump key: down" in s for s in q["lines"])
        and any("jump key: push" in s and "driving" in s for s in q["lines"])
        and any("jump key: over" in s for s in q["lines"])
        and any("jump key: not now" in s for s in q["lines"]),
        "the page gets the key's event lines: %s"
        % [s.split("jump key: ")[1][:28] for s in q["lines"] if "jump key: " in s],
    ),
    (
        0.5 < t_push - t_first - (T_JUMP - 1.6) < 1.6 + (0.133 - C.H_LO) / C.H_RATE + C.JKEY_SETTLE,
        "the push comes %.2f s after the press (down at %.0f mm/s + %.1f s)"
        % (t_push - t_first - (T_JUMP - 1.6), 1000 * C.H_RATE, C.JKEY_SETTLE),
    ),
    (
        len(jk) > 30 and {0, 1, 2} <= set(jk) and jk[-1] == 0,
        "page status: jk went through %s, ready again at the end" % sorted({x for x in jk if x is not None}),
    ),
    (
        not q["ctl"].trips
        or all(
            w in ("Ctrl-C", "signal") or "Ctrl" in str(w) or "interrupt" in str(w).lower() for _, w in q["ctl"].trips
        ),
        "no trip before the end: %s" % q["ctl"].trips,
    ),
    (
        run_rows.sum() > 1300 and abs(vx.max() - 0.5 * C.VX_LIM) < 1e-6,
        "RUN to the end with the stick's command: %d rows, vx cmd max %.2f"
        % (run_rows.sum(), vx.max() if len(vx) else -1),
    ),
    (
        all(m["tilt"] is not None and m["tilt"] < 30 for m in q["status"] if m["state"] == "RUN"),
        "tilt in RUN below 30 deg: max %.1f" % max([m["tilt"] for m in q["status"] if m["state"] == "RUN"] or [-1]),
    ),
]
q0 = one([], 47833, 47834)
ph0 = q0["col"]("jump")[q0["col"]("state") == 2]
checks += [
    (
        (ph0 == 0).all()
        and not any("jump key" in s for s in q0["lines"])
        and all(m.get("jk") is None for m in q0["status"]),
        "without --jump-key the button does nothing and the page has no jump key (status jk absent)",
    ),
    (
        not q0["ctl"].trips
        or all("Ctrl" in str(w) or "interrupt" in str(w).lower() or w in ("signal",) for _, w in q0["ctl"].trips),
        "... and no trip: %s" % q0["ctl"].trips,
    ),
]
for ok, what in checks:
    print("  %-4s %s" % ("ok" if ok else "FAIL", what))
    if not ok:
        fails.append(what)
if not fails:
    import shutil
    shutil.rmtree(q["tmp"])
    shutil.rmtree(q0["tmp"])
print("RUN.PY + JUMP KEY OK" if not fails else "FAILED %s (logs in %s, %s)" % (fails, q["tmp"], q0["tmp"]))
sys.exit(1 if fails else 0)
