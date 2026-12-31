"""Check speed limits, acceleration and jump gating with simulated WebPad input.
Verify stale and reconnected inputs cannot replay a jump and wheel velocity
is sampled only once per tick."""
import json
import os
import signal
import socket
import sys
import tempfile

import numpy as np

from microchick.paths import ROOT

from microchick.calibration import calib as CAL
from microchick.control import config as C
from microchick.drivers import dm_motor as dm
from microchick.simulation import checks as T
from microchick.policy import spec
from microchick.teleop import front, webpad as W
from microchick.simulation.fakehw import ImuLink
from microchick.drivers.imu import Imu
from microchick.simulation.backend import Sim
from sim_runner import run_simulated

T_END = 15.0


def one(opts, cmd_port, status_port, moves=None, mute=None, padmap=None):
    tmp = tempfile.mkdtemp(prefix="chick-run-fast-")
    c = T.calib_from(T.TRUTH)
    c["ports"].update(can="sim", imu="sim", pad="web")
    c["pad"] = dict(padmap or W.PADMAP)
    for step in CAL.STEPS:
        CAL.mark(c, step)
    CAL.save(c, os.path.join(tmp, "calib.json"))
    sim = Sim(build="skeleton", truth=T.TRUTH)
    hub = W.Hub(cmd_port)                               # the server's half, without HTTP
    listen = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    listen.bind(("127.0.0.1", status_port))
    listen.setblocking(False)
    seen = []

    def press(k):
        hub.counts[k] += 1
        hub.forward(True, ev=k)

    def stick(vx, wz, dm_):
        hub.last = (vx, wz, dm_)

    script = [(0.3, lambda: press("start")), (1.6, lambda: press("start")), (1.7, sim.release)]
    script += [
        (t_, (lambda k=k_: press(k)) if isinstance(k_, str) else (lambda k=k_: stick(*k)))
        for t_, k_ in moves or ((3.0, (0.5, 0.0, 1)), (6.0, (1.0, 0.0, 1)), (9.0, (1.0, 1.0, 1)), (11.0, (0.0, 0.0, 0)))
    ]
    script += [(T_END, lambda: os.kill(os.getpid(), signal.SIGINT))]
    tick = [0]

    def sleep_until(t):
        sim.advance_to(t)
        while script and script[0][0] <= sim.clock():
            script.pop(0)[1]()
        tick[0] += 1
        seen.append((sim.clock(), sim.v_fwd()))
        if tick[0] % 6 == 0 and not (mute and mute[0] <= sim.clock() < mute[1]):        # the page's 30 packets / s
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
    return dict(
        ctl=ctl,
        sim=sim,
        meta=meta,
        L=L,
        status=status,
        lines=[m["line"] for m in lines],
        tmp=tmp,
        seen=np.array(seen),
        col=lambda n: L[:, meta["columns"].index(n)],
    )


fails = []
q = one(
    [
        "--policy",
        os.path.join(ROOT, "models/v12c/policy.npz"),
        "--vx-lim",
        "2.0:1.0",
        "--vx-acc",
        "2",
        "--a-lat",
        "2",
        "--vx-expo",
        "0.5",
        "--jump-key",
        "10",
    ],
    47841,
    47842,
)
c = q["ctl"]
run_rows = q["col"]("state") == 2
t, vx, wz = q["col"]("t")[run_rows], q["col"]("vx")[run_rows], q["col"]("wz")[run_rows]
t0 = t[0] - 1.6 if len(t) else 0.0                      # the log's clock at the simulator's 0


def at(x, a):
    return float(x[np.searchsorted(t - t0, a)]) if len(t) and t[-1] - t0 > a else float("nan")


S = q["seen"]
def vm(a, b):
    return float(S[(S[:, 0] >= a) & (S[:, 0] < b), 1].mean())
tilt = max([m["tilt"] for m in q["status"] if m["state"] == "RUN" and m["tilt"] is not None] or [-1])
checks = [
    (
        (c.vx_lim, c.vx_back, c.vx_acc, c.a_lat, c.vx_expo, c.v_amax) == (2.0, 1.0, 2.0, 2.0, 0.5, 4.0),
        "the options reach the controller: %s" % ((c.vx_lim, c.vx_back, c.vx_acc, c.a_lat, c.vx_expo, c.v_amax),),
    ),
    (
        abs(at(vx, 5.9) - 0.625) < 1e-5 and abs(at(vx, 8.9) - 2.0) < 1e-5,
        "speed command %.3f at half stick, %.3f at full" % (at(vx, 5.9), at(vx, 8.9)),
    ),
    (
        abs(at(wz, 10.9) - 1.0) < 1e-5 and abs(at(vx, 10.9) - 2.0) < 1e-5,
        "full stick + full turn: %.2f m/s, %.2f rad/s (2 m/s2 sideways)" % (at(vx, 10.9), at(wz, 10.9)),
    ),
    (
        0.5 < vm(5.0, 6.0) < 0.8 and 1.8 < vm(8.0, 9.0) < 2.15 and abs(vm(14.0, 15.0)) < 0.25,
        "the simulated robot drives %.2f, %.2f m/s and stands at the end (%.2f)"
        % (vm(5.0, 6.0), vm(8.0, 9.0), vm(14.0, 15.0)),
    ),
    (
        not c.trips or all("Ctrl" in str(w) or "interrupt" in str(w).lower() or w in ("signal",) for _, w in c.trips),
        "no trip before the end: %s" % c.trips,
    ),
    (
        run_rows.sum() > 1900 and 0 < tilt < 36,
        "RUN to the end (%d rows), tilt %.0f deg at most" % (run_rows.sum(), tilt),
    ),
]
# the jump key with a raised limit for a jump at speed
j = one(
    [
        "--policy",
        os.path.join(ROOT, "models/v12c/policy.npz"),
        "--vx-lim",
        "1.0:0.8",
        "--vx-acc",
        "2",
        "--a-lat",
        "2",
        "--jump-key",
        "10",
        "--jump-vmax",
        "1.0",
    ],
    47843,
    47844,
    moves=((3.0, (1.0, 0.0, 1)), (7.0, "jump"), (12.0, (0.0, 0.0, 0))),
)
cj = j["ctl"]
rj = j["col"]("state") == 2
phj, vxj = j["col"]("jump")[rj], j["col"]("vx")[rj]
pj = np.flatnonzero((phj[1:] == 1) & (phj[:-1] == 0))
Sj = j["seen"]
def vj(a, b):
    return float(Sj[(Sj[:, 0] >= a) & (Sj[:, 0] < b), 1].mean())
tiltj = max([m["tilt"] for m in j["status"] if m["state"] == "RUN" and m["tilt"] is not None] or [-1])
checks += [
    (
        abs(cj.jkey_vmax - 1.0) < 1e-9 and (cj.vx_lim, cj.vx_back) == (1.0, 0.8),
        "--jump-vmax reaches the controller: %.2f (stick %.1f / %.1f)" % (cj.jkey_vmax, cj.vx_lim, cj.vx_back),
    ),
    (
        len(pj) == 1 and abs(float(vxj[pj[0]]) - 1.0) < 1e-5 and {1, 2, 3, 4, 5, 6, 7} <= set(phj.astype(int)),
        "one jump at the speed command %.2f m/s, all phases" % (float(vxj[pj[0]]) if len(pj) else float("nan")),
    ),
    (
        any("jump key: push" in s and "driving" in s for s in j["lines"])
        and any("jump key: over" in s for s in j["lines"]),
        "the page gets its lines: %s" % [s.split("jump key: ")[1][:100] for s in j["lines"] if "jump key: " in s],
    ),
    (
        0.85 < vj(10.5, 12.0) < 1.15 and abs(vj(14.0, 15.0)) < 0.25,
        "it drives %.2f m/s after the jump and stands at the end (%.2f)" % (vj(10.5, 12.0), vj(14.0, 15.0)),
    ),
    (
        (
            not cj.trips
            or all("Ctrl" in str(w) or "interrupt" in str(w).lower() or w in ("signal",) for _, w in cj.trips)
        )
        and rj.sum() > 1900
        and 0 < tiltj < 30,
        "no trip before the end (%s), RUN to the end (%d rows), tilt %.0f deg at most" % (cj.trips, rj.sum(), tiltj),
    ),
]


def halves(x):
    """Ticks in RUN whose logged wheel speed is half of what the wheel angle moved, and the ticks looked at."""
    run_, n, m = x["col"]("state") == 2, 0, 0
    for s in "lr":
        ang, w = x["col"]("whl_" + s)[run_].astype(float), x["col"]("dwhl_" + s)[run_].astype(float)
        d = ((np.diff(ang) + 12.5) % 25.0 - 12.5) * C.IO_HZ          # the drives' angle wraps at +-12.5 rad
        mv = np.abs(d) > 8.0
        n, m = n + int(mv.sum()), m + int((np.abs(w[1:][mv] / d[mv] - 0.5) < 0.03).sum())
    return m, n


hq, hj = halves(q), halves(j)
# the page's packets stop 0.5 s after the jump key, for good: no jump, then the usual trip
ma = one(
    [
        "--policy",
        os.path.join(ROOT, "models/v12c/policy.npz"),
        "--vx-lim",
        "0.6:0.6",
        "--vx-acc",
        "2",
        "--a-lat",
        "2",
        "--jump-key",
        "10",
        "--jump-vmax",
        "0.6",
    ],
    47845,
    47846,
    moves=((3.0, (1.0, 0.0, 1)), (7.0, "jump")),
    mute=(7.5, 99.0),
)
# ... for 1 s, with the default limit: no jump either, not after they are back; it drives on
mb = one(["--jump-key", "10"], 47847, 47848, moves=((5.0, (1.0, 0.0, 1)), (7.0, "jump")), mute=(7.3, 8.3))
pha, phb = ma["col"]("jump")[ma["col"]("state") == 2], mb["col"]("jump")[mb["col"]("state") == 2]
Sb = mb["seen"]
# the log's JSON holds what the run used (not the options as given + config's defaults)
mr = q["meta"].get("run", {})
# ... and a calibration made with a gamepad (its key numbers) still starts from the page
gp = one(
    ["--policy", os.path.join(ROOT, "models/v12c/policy.npz")],
    47849,
    47850,
    moves=((3.0, (0.5, 0.0, 1)),),
    padmap=T.PAD,
)
gst = gp["col"]("state")
checks += [
    (
        mr.get("vx_lim") == 2.0
        and mr.get("vx_back") == 1.0
        and mr.get("vx_acc") == 2.0
        and mr.get("a_lat") == 2.0
        and mr.get("vx_expo") == 0.5
        and mr.get("v_amax") == c.v_amax == 4.0
        and mr.get("jkey_vmax") == c.jkey_vmax
        and mr.get("jkey_kp") == 10.0
        and "--vx-lim" in mr.get("argv", []),
        "the log's JSON has the run's own numbers: %s"
        % {k: mr.get(k) for k in ("vx_lim", "vx_back", "vx_acc", "a_lat", "vx_expo", "v_amax", "jkey_vmax")},
    ),
    (
        (gst == 2).sum() > 1000
        and gp["meta"].get("run", {}).get("padmap", {}).get("start") == W.KEY_START
        and float(gp["seen"][gp["seen"][:, 0] > 6.0, 1].mean()) > 0.1,
        "calibrated with a gamepad, driven from the page: START works (%d ticks in RUN), it drives %.2f m/s"
        % ((gst == 2).sum(), float(gp["seen"][gp["seen"][:, 0] > 6.0, 1].mean())),
    ),
]
checks += [
    (
        hq[0] == 0 and hj[0] == 0 and min(hq[1], hj[1]) > 1000,
        "no logged wheel speed is half the angle's: %d of %d, %d of %d ticks" % (hq + hj),
    ),
    (
        (pha == 0).all()
        and any("no data from the pad" in s for s in ma["lines"])
        and any("gamepad lost" in str(w) for _, w in ma["ctl"].trips),
        "packets stop 0.5 s after the key: no jump (%s), then the trip %s"
        % (
            [s.split("jump key: ")[1][:44] for s in ma["lines"] if "jump key: given" in s],
            [w for _, w in ma["ctl"].trips][:1],
        ),
    ),
    (
        (phb == 0).all()
        and any("no data from the pad" in s for s in mb["lines"])
        and len(phb) > 1900
        and all("Ctrl" in str(w) or w in ("signal",) for _, w in mb["ctl"].trips)
        and float(Sb[(Sb[:, 0] > 10.0) & (Sb[:, 0] < 12.0), 1].mean()) > 0.2,
        "packets gone for 1 s: no jump, none after they are back, it drives on (%.2f m/s), no trip"
        % float(Sb[(Sb[:, 0] > 10.0) & (Sb[:, 0] < 12.0), 1].mean()),
    ),
]
# 4 m/s: with models/v13p4 and --late-wheel-angles only, by the network's file and not by its name
V13 = ["--policy", os.path.join(ROOT, "models/v13p4/policy.npz")]
R4 = ["--vx-lim", "4:1", "--vx-acc", "0.7", "--a-lat", "2"]
f4 = one(front.MODES[front.FAST]["args"], 47851, 47852, moves=((3.0, (1.0, 0.0, 1)), (10.0, (0.0, 0.0, 0))))
c4, r4 = f4["ctl"], f4["meta"].get("run", {})
v4 = f4["col"]("vx")[f4["col"]("state") == 2]
d4 = np.diff(v4) * C.IO_HZ
S4 = f4["seen"]
checks += [
    (
        any("jump key disabled" in s for s in f4["lines"]) and any("jump key up to 1.00 m/s" in s for s in j["lines"]),
        "the startup message reports the actual jump setting for each policy",
    ),
    (
        (c4.vx_lim, c4.vx_back, c4.vx_acc, c4.vx_brake, c4.v_amax, c4.late_ok) == (4.0, 1.0, 0.7, 1.5, 4.0, True)
        and r4.get("vx_brake") == 1.5
        and r4.get("vx_lim") == 4.0
        and mr.get("vx_brake", 0) is None
        and gp["ctl"].v_amax == spec.V_AMAX,
        "v13p4 with 4:1, 0.7, brake 1.5 and --late-wheel-angles: taken, follower %.1f m/s2, and in the log's JSON"
        % c4.v_amax,
    ),
    (
        abs(float(v4.max()) - 4.0) < 1e-5 and abs(float(d4.max()) - 0.7) < 0.01 and abs(float(d4.min()) + 1.5) < 0.01,
        "the command goes up at %.2f and down at %.2f m/s2, to %.2f m/s" % (d4.max(), d4.min(), v4.max()),
    ),
    (
        float(S4[(S4[:, 0] > 9.0) & (S4[:, 0] < 10.0), 1].mean()) > 3.3
        and abs(float(S4[S4[:, 0] > 14.0, 1].mean())) < 0.3
        and all("Ctrl" in str(w) or w in ("signal",) for _, w in c4.trips),
        "it drives %.2f m/s and stands at the end, no trip before it"
        % float(S4[(S4[:, 0] > 9.0) & (S4[:, 0] < 10.0), 1].mean()),
    ),
]
other = os.path.join(tempfile.mkdtemp(prefix="chick-v13p4-"), "v13p4", "policy.npz")  # the name, but v12c's file
os.makedirs(os.path.dirname(other))
open(other, "wb").write(open(os.path.join(ROOT, "models/v12c/policy.npz"), "rb").read())
for k, (o_, want) in enumerate(
    (
        (V13 + R4, "goes with --late-wheel-angles"),
        (V13 + ["--vx-lim", "4.1:1", "--late-wheel-angles"], "<= 4.0 m/s"),
        (["--policy", os.path.join(ROOT, "models/v12c/policy.npz")] + R4 + ["--late-wheel-angles"], "<= 2.0 m/s"),
        (["--policy", other] + R4 + ["--late-wheel-angles"], "<= 2.0 m/s"),
        (V13 + ["--vx-brake", "0"], "brake ramp"),
    )
):
    try:
        one(o_, 47853 + 2 * k, 47854 + 2 * k)
        said_ = "TAKEN"
    except AssertionError as ex:
        said_ = str(ex)
    checks.append((want in said_, "%s refused: %s" % (" ".join(o_[-4:]), said_)))
for ok, what in checks:
    print("  %-4s %s" % ("ok" if ok else "FAIL", what))
    if not ok:
        fails.append(what)
if not fails:
    import shutil
    shutil.rmtree(q["tmp"])
    shutil.rmtree(j["tmp"])
    shutil.rmtree(ma["tmp"])
    shutil.rmtree(mb["tmp"])
print("RUN.PY + FAST RANGE OK" if not fails else "FAILED %s (log in %s)" % (fails, q["tmp"]))
sys.exit(1 if fails else 0)
