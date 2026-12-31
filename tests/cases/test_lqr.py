"""src/microchick/policy/lqr.py in the simulated hardware (the real controller, bytes on the wire): hand-overs away
from the balance
pitch, grip from good to poor, late commands, pushes, a wrong balance pitch, driving and turning, and the start
with the hand carrying most of the weight.   python tests/cases/test_lqr.py [--fit] [--gains config/lqr/skeleton.json]
--fit: find the balance pitch as the IMU reads it (the pitch bias after 12 s) and write the gains file."""
import json
import math
import os
import sys

import numpy as np

from microchick.paths import ROOT


import mujoco
from microchick.control import controller as control
from microchick.policy import lqr
from tools.analysis import lqr_design as D
from microchick.simulation import checks as T

CI = control.COLUMNS.index
FAILS = []
WHEEL_MAX, TRAVEL_MAX = 40.0, 0.5  # limits for "stands": mean wheel speed (rad/s), distance from the start (m)
SPIN_MAX = 80.0  # limit for a wheel that has lost the ground before the controller stops (rad/s)


def check(ok, what):
    print("  %-4s %s" % ("ok" if ok else "FAIL", what), flush=True)
    if not ok:
        FAILS.append(what)


class NoPolicy:
    def __call__(self, o):
        raise AssertionError("the policy must not be asked in LQR mode")


def case(g, friction=0.6, off=0.0, secs=6.0, d_cmd=0.002, kick=0.0, script=None, lift=0.0, t_lift=0.0, build="skeleton",
         lift_in_hold=True, air=0.0, sweep=None):
    """off: pitch the hand holds, in deg from the balance pitch (nose down +).
    lift: share of the weight the hand carries (in HOLD when lift_in_hold, and for t_lift s of RUN).
    air: for this many seconds of RUN the body is pinned 3 cm up, both wheels off the ground, then dropped."""
    r = T.Rig(NoPolicy(), build=build, d_cmd=d_cmd)
    r.ctl.lqr = lqr.Lqr(g)
    if sweep:
        r.ctl.lqr.excite = lqr.sweep_plan(sweep)
    s = r.sim
    s.m.geom_friction[:, 0] = friction
    off = off + math.degrees(
        g["sim"]["balance_pitch"] - g["sim"]["start_pitch"]
    )  # the model's start pose is not the balance pose
    if off:
        d, q = math.radians(off), np.zeros(4)
        mujoco.mju_mulQuat(q, s.hand_quat, np.array([math.cos(d / 2), 0.0, math.sin(d / 2), 0.0]))
        s.hand_quat = q
    if lift:  # the hand carries part of the weight for t_lift s of RUN, then lets go
        W, stiff, st = 9.81 * float(s.m.body_mass.sum()), s._hand_force, dict(t0=None, p0=None)

        def hand_force():
            dd = s.d
            if r.ctl.state == control.RUN:
                if st["t0"] is None:
                    st["t0"], st["p0"] = dd.time, dd.qpos[0:3].copy()
                if dd.time - st["t0"] < t_lift:
                    f = 150.0 * (st["p0"] - dd.qpos[0:3]) - 6.0 * dd.qvel[0:3]
                    f[2] = lift * W
                    dd.xfrc_applied[s.base, 0:3] = f
                return
            stiff()
            if lift_in_hold:
                dd.xfrc_applied[s.base, 2] = lift * W
        s._hand_force, s.release = hand_force, (lambda: None)
    if air:
        stiff2, st2 = s._hand_force, dict(t0=None, pose=None)

        def pinned():
            dd = s.d
            if r.ctl.state == control.RUN or st2["t0"] is not None:
                if st2["t0"] is None:
                    st2["t0"], st2["pose"] = dd.time, dd.qpos[0:7].copy()
                    st2["pose"][2] += 0.03
                if dd.time - st2["t0"] < air:
                    dd.qpos[0:7] = st2["pose"]
                    dd.qvel[0:6] = 0.0
                return
            stiff2()
        s._hand_force, s.release = pinned, (lambda: None)
    x0 = [None]
    T.start_sequence(r)
    r.at(1.6, lambda: x0.__setitem__(0, s.d.qpos[0:2].copy()))
    if kick:
        r.at(4.0, lambda: s.kick([kick, 0.0]))
    if script:
        script(r)
    control.run_loop(r.ctl, s.sleep_until, t_end=1.6 + secs, on_tick=r.on_tick)
    L = r.log.array()
    run = L[L[:, 1] == control.CODE[control.RUN]]
    if len(run) == 0:
        nan = float("nan")
        return dict(
            up=False,
            t=0.0,
            wmax=0.0,
            dist=0.0,
            wabs=0.0,
            tau_max=nan,
            tau_rms=nan,
            swing=nan,
            bias=nan,
            pitch_end=nan,
            v_end=nan,
            wz_end=nan,
            state=r.ctl.state,
            out=list(r.out),
            trips=list(r.ctl.trips),
            rig=r,
            run=run,
        )
    w = (run[:, CI("dwhl_l")] + run[:, CI("dwhl_r")]) / 2
    tau = run[:, CI("tauw_l")]
    p = np.degrees(np.arctan2(run[:, CI("g0")], -run[:, CI("g2")]))
    up = not r.ctl.trips and len(run) * 0.005 > secs - 0.3
    dist = float(np.linalg.norm(s.d.qpos[0:2] - x0[0])) if x0[0] is not None else float("nan")
    return dict(
        up=up,
        t=len(run) * 0.005,
        wmax=float(np.abs(w).max()),
        dist=dist,
        tau_rms=float(tau.std()),
        tau_max=float(np.abs(tau).max()),
        pitch_end=float(p[-200:].mean()) if up else float("nan"),
        swing=float(np.ptp(p[-400:])) if up else float("nan"),
        bias=math.degrees(r.ctl.lqr.bias),
        rig=r,
        run=run,
        v_end=float(np.mean([x[1] for x in r.samples[-200:]])),
        wz_end=float(np.mean([x[2] for x in r.samples[-200:]])),
        trips=list(r.ctl.trips),
        state=r.ctl.state,
        out=list(r.out),
        wabs=float(max(np.abs(run[:, CI("dwhl_l")]).max(), np.abs(run[:, CI("dwhl_r")]).max())),
    )


def stands(c):
    return c["up"] and c["wmax"] < WHEEL_MAX and c["dist"] < TRAVEL_MAX


def main():
    path = os.path.join(ROOT, "config/lqr/skeleton.json")
    if "--gains" in sys.argv:
        path = sys.argv[sys.argv.index("--gains") + 1]
    if "--fit" in sys.argv:
        P = D.model_params("skeleton")
        K, poles, ol = D.design(P)
        r0 = T.Rig(NoPolicy(), build="skeleton")  # the pitch the IMU reads in the model's start pose
        T.start_sequence(r0, t_run=1e9)
        control.run_loop(r0.ctl, r0.sim.sleep_until, t_end=1.5, on_tick=r0.on_tick)
        L = r0.log.array()
        p_start = float(np.arctan2(L[-50:, CI("g0")], -L[-50:, CI("g2")]).mean())
        g = D.gains(P, K, p_start)
        g["sim"] = dict(start_pitch=p_start, balance_pitch=p_start)
        c = case(g, secs=12.0)
        assert c["up"], c["trips"]
        g = D.gains(P, K, p_start + math.radians(c["bias"]))
        g["sim"] = dict(
            start_pitch=p_start, balance_pitch=g["pitch0"]
        )  # for case(): where this simulator starts / balances
        os.makedirs(os.path.dirname(path), exist_ok=True)
        json.dump(g, open(path, "w"), indent=1)
        Kf, _, _ = D.design(P, weights=D.FIRM)
        json.dump(
            dict(D.gains(P, Kf, g["pitch0"], weights=D.FIRM), sim=g["sim"]),
            open(path.replace(".json", "-firm.json"), "w"),
            indent=1,
        )
        print(
            "balance pitch: start pose %.2f deg, after 12 s of LQR %.2f deg -> %s"
            % (math.degrees(p_start), math.degrees(g["pitch0"]), path)
        )
    g = json.load(open(path))
    print(
        "K %s, balance pitch %.2f deg, torque limit %.2f N m per wheel"
        % (np.round(g["K"], 3), math.degrees(g["pitch0"]), g["u_max"])
    )
    # inside the pitch window of the second START (the simulated hand holds +-0.3 deg)
    E = math.degrees(g["start_pitch_max"]) - 0.5
    print("hand-over (held up to %.1f deg from the balance pitch, let go 50 ms after START), 6 s:" % E)
    for mu in (0.6, 0.35, 0.2, 0.15):
        for dc in (0.002, 0.008):
            cs = [case(g, friction=mu, off=o, d_cmd=dc) for o in (-E, -3.0, 0.0, 3.0, E)]
            check(
                all(stands(c) for c in cs),
                "friction %.2f, command delay %.0f ms: stands %d/5, wheel max %.0f rad/s, travel max %.2f m, "
                "torque max %.3f N m, "
                "pitch swing at the end %.2f deg"
                % (
                    mu,
                    dc * 1e3,
                    sum(stands(c) for c in cs),
                    max(c["wmax"] for c in cs),
                    max(c["dist"] for c in cs),
                    max(c["tau_max"] for c in cs),
                    max(c["swing"] for c in cs if c["up"]) if any(c["up"] for c in cs) else float("nan"),
                ),
            )
    print("push of 0.4 m/s (the training size) 2.4 s after the hand-over:")
    for mu in (0.6, 0.2):
        cs = [case(g, friction=mu, kick=k) for k in (0.4, -0.4)]
        check(
            all(stands(c) for c in cs),
            "friction %.2f: stands %d/2, wheel max %.0f rad/s, travel %.2f m"
            % (mu, sum(stands(c) for c in cs), max(c["wmax"] for c in cs), max(c["dist"] for c in cs)),
        )
    print("balance pitch in the gains off by +-3 deg (model vs robot):")
    for e in (-3.0, 3.0):
        g2 = dict(g, pitch0=g["pitch0"] + math.radians(e))
        c = case(g2, secs=12.0)
        check(
            stands(c) and abs(c["bias"] + e) < 1.0,
            "pitch0 %+.0f deg: stands %s, pitch bias learned %+.2f deg, travel %.2f m, wheel max %.0f"
            % (e, c["up"], c["bias"], c["dist"], c["wmax"]),
        )
    print("drive and turn from the pad:")
    PAD = T.PAD
    def fwd(r):
        r.at(3.0, lambda: (r.pad.hold(PAD["deadman"]), r.pad.set_axis(PAD["vx_axis"], -1.0)))
    c = case(g, secs=8.0, script=fwd)
    check(
        c["up"] and abs(c["v_end"] - control.C.VX_LIM) < 0.08,
        "forward command %.1f m/s: speed %.2f m/s, wheel max %.0f" % (control.C.VX_LIM, c["v_end"], c["wmax"]),
    )

    def turn(r):
        r.at(3.0, lambda: (r.pad.hold(PAD["deadman"]), r.pad.set_axis(PAD["wz_axis"], -1.0)))
    c = case(g, secs=8.0, script=turn)
    check(
        c["up"] and abs(c["wz_end"] - control.C.WZ_LIM) < 0.3,
        "turn command %.1f rad/s: yaw rate %.2f rad/s, travel %.2f m" % (control.C.WZ_LIM, c["wz_end"], c["dist"]),
    )
    print(
        "start: %.1f deg ahead of the balance pitch, the hand takes 80 %% of the weight for the first second of RUN:"
        % E
    )
    for mu in (0.6, 0.35, 0.2):
        c = case(g, friction=mu, off=E, lift=0.8, t_lift=1.0, secs=8.0, lift_in_hold=False)
        run = c["run"]
        w = np.abs((run[:, CI("dwhl_l")] + run[:, CI("dwhl_r")]) / 2)
        tripped = bool(c["trips"])
        check(
            (c["up"] and w[600:].max() < 5.0) or (tripped and "spinning" in c["trips"][0][1] and c["wabs"] < SPIN_MAX),
            "friction %.2f: %s; wheel max while lifted %.0f rad/s; travel %.2f m"
            % (
                mu,
                ("stopped: " + c["trips"][0][1]) if tripped else "stands, later wheel max %.1f" % w[600:].max(),
                w[:200].max(),
                c["dist"],
            ),
        )
    print("both wheels off the ground for 1 s right after the hand-over, body ~14 deg nose down:")
    for mu in (0.6, 0.2):
        c = case(g, friction=mu, off=5.4, air=1.0, secs=6.0)
        why = c["trips"][0][1] if c["trips"] else ""
        check(
            "spinning" in why and c["t"] < 0.8 and c["wabs"] < SPIN_MAX and c["dist"] < 0.3,
            "friction %.2f: %s after %.2f s, wheel max %.0f rad/s, moved %.2f m"
            % (mu, ("stopped (" + why + ")") if why else "NOT stopped", c["t"], c["wabs"], c["dist"]),
        )
    print("the second START far from the balance pitch, or with the weight in the hand:")
    c = case(g, secs=3.0)
    hips = -(c["run"][-200:, CI("tau_hip_l")] + c["run"][-200:, CI("tau_hip_r")]).mean()
    check(
        c["up"] and hips > g["load_tau_min"] + 0.05,
        "standing free the hips report %.2f N m (start needs %.2f)" % (hips, g["load_tau_min"]),
    )
    c = case(g, off=-17.7 - math.degrees(g["pitch0"]), secs=2.0)
    msg = [o for o in c["out"] if "RUN refused" in o]
    check(
        c["state"] == control.HOLD and c["t"] == 0.0 and msg and "pitch" in msg[-1],
        "held at -17.7 deg (%.1f from the balance pitch): %s"
        % (
            -17.7 - math.degrees(g["pitch0"]),
            msg[-1].split("RUN refused: ")[-1]
            if msg
            else "RUN started, ran %.2f s, trips %s" % (c["t"], [t[1] for t in c["trips"]]),
        ),
    )
    c = case(g, lift=0.8, t_lift=0.0, secs=2.0)
    msg = [o for o in c["out"] if "RUN refused" in o]
    check(
        c["state"] == control.HOLD and c["t"] == 0.0 and msg and "weight" in msg[-1],
        "hand carries 80 %% of the weight in HOLD: %s" % (msg[-1].split("RUN refused: ")[-1] if msg else "RUN started"),
    )
    for o in (-E - 1.5, E + 1.5):
        c = case(g, off=o, secs=2.0)
        msg = [x for x in c["out"] if "RUN refused" in x]
        check(
            c["t"] == 0.0 and msg and "pitch" in msg[-1],
            "held %+.1f deg from the balance pitch: %s"
            % (o, msg[-1].split("RUN refused: ")[-1] if msg else "RUN started"),
        )
    for lift in (0.3, 0.1):
        c = case(g, lift=lift, t_lift=0.0, secs=3.0)
        msg = [x for x in c["out"] if "RUN refused" in x]
        check(
            (c["t"] == 0.0 and bool(msg)) if lift > 0.2 else stands(c),
            "hand carries %.0f %% of the weight in HOLD: %s"
            % (lift * 100, msg[-1].split("RUN refused: ")[-1] if msg else "RUN starts, stands %s" % stands(c)),
        )
    print(
        "wheel speed from the reported angle (default) against the drive's speed, "
        "driving 0.3 m/s through the angle wrap:"
    )

    def fwd2(r):
        r.at(2.0, lambda: (r.pad.hold(PAD["deadman"]), r.pad.set_axis(PAD["vx_axis"], -1.0)))
    c = case(g, secs=12.0, script=fwd2)
    run = c["run"]
    ang, rep_ = run[:, CI("dwhl_l")], run[:, CI("dwrep_l")]
    wraps = int(np.sum(np.abs(np.diff(run[:, CI("whl_l")])) > 12.0))
    err = ang - np.r_[rep_[0], rep_[:-1]]                              # the angle difference is half a tick older
    # the simulated drive cuts its speed down to 12 bit (0.137 rad/s steps, mean 0.07 low); a missed wrap would
    # read 5000 rad/s
    check(
        c["up"] and wraps >= 2 and np.abs(err).max() < 1.5 and abs(err.mean()) < 0.12 and np.abs(ang).max() < 15.0,
        "%d wraps of the wheel angle; speed from the angle - drive's speed: mean %+.3f, "
        "max %.2f rad/s (speed up to %.1f)"
        % (wraps, err.mean(), np.abs(err).max(), np.abs(rep_).max()),
    )
    print(
        "sweep identification (run.py --lqr-sweep, tools/analysis/sweep_fit.py): the simulator must read as the "
        "model it was built from:"
    )
    import tempfile
    from tools.analysis import sweep_fit as SF
    c = case(g, secs=19.0, sweep="0.02:12")
    tmp = tempfile.mkdtemp(prefix="chick-sweep-")
    c["rig"].log.array().astype(np.float32).tofile(os.path.join(tmp, "s.f32"))
    json.dump(dict(columns=control.COLUMNS, lqr=g), open(os.path.join(tmp, "s.json"), "w"))
    sw = SF.analyse(os.path.join(tmp, "s.f32"), show=False)
    rows = [x for x in sw[0]["rows"] if 5.0 <= x[0] <= 25.0] if sw else []
    ratio = [x[1] / x[4] for x in rows]
    check(
        c["up"] and len(rows) > 15 and 0.75 < min(ratio) and max(ratio) < 1.25 and min(x[3] for x in rows) > 0.9,
        "stands through a +-0.02 N m sweep; wheel speed per torque, "
        "5-25 Hz: %.2f..%.2f of the model (coherence >= %.2f); at 17 Hz %.0f rad/s per N m, model %.0f"
        % (
            min(ratio) if ratio else 0,
            max(ratio) if ratio else 0,
            min(x[3] for x in rows) if rows else 0,
            min(rows, key=lambda x: abs(x[0] - 17.2))[1] if rows else 0,
            min(rows, key=lambda x: abs(x[0] - 17.2))[4] if rows else 0,
        ),
    )
    print("run.py --lqr without any policy file:")
    import tempfile
    from microchick.calibration import calib as CAL
    from microchick.control import run as RUN
    tmp = tempfile.mkdtemp(prefix="chick-lqr-")
    cal = T.calib_from(T.TRUTH)
    cal["ports"].update(can="sim", imu="sim")
    for step in CAL.STEPS:
        CAL.mark(cal, step)
    CAL.save(cal, os.path.join(tmp, "calib.json"))

    class Reached(Exception):
        pass

    def devices(c_):
        raise Reached()
    try:
        RUN.main(
            [
                "--calib",
                os.path.join(tmp, "calib.json"),
                "--log-dir",
                tmp,
                "--no-rt",
                "--lqr",
                path,
                "--lqr-sweep",
                "0.008:20,0.02:20",
                "--policy",
                os.path.join(tmp, "missing.npz"),
            ],
            devices=devices,
        )
        got = "returned"
    except Reached:
        got = "reached the devices"
    except BaseException as e:                                  # noqa: B902  (sys.exit / FileNotFoundError)
        got = "stopped before the devices: %s %s" % (type(e).__name__, str(e)[:80])
    check(got == "reached the devices", "start-up with --lqr and a missing policy.npz: " + got)
    print("FAILED: %d" % len(FAILS) if FAILS else "LQR OK")
    sys.exit(1 if FAILS else 0)


if __name__ == "__main__":
    main()
