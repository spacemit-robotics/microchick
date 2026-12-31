"""Exercise jump phases with the v10bc policy and simulated motor feedback.

Cover pad input during each phase, emergency stop, servo lag, weak thrust,
landing on one wheel, vibration and errors in predicted flight duration.
Compare accelerometer-based height estimates with simulated wheel clearance."""
import math
import multiprocessing
import os
import sys

import mujoco
import numpy as np

from microchick.paths import ROOT


from microchick.control import config as C
from microchick.control import controller as control
from tools.analysis import jump_fit
from microchick.simulation import checks as T
from microchick.policy import spec
from microchick.policy.teacher import hip_table

# Allowed early / late contact detection (s) and minimum wheel clearance (mm).
EARLY, LATE, UP = 0.011, 0.021, 30.0
# the wheels' height jump_fit computes from the free flight may differ from the rig's by the larger of these
ACC_MM, ACC_PART = 8.0, 0.15
POLICY = os.path.join(ROOT, "models/v10bc/policy.npz")
PAD = T.PAD
JUMP_KEY = 99  # the pad code of the jump key in these tests (run.py --jump-key: webpad.KEY_JUMP)
# Airborne torque fixture (left, right) in N m. Asymmetric vibration challenges the contact detector.
RATTLE = [
    (-0.01, 0.04),
    (0.25, 0.03),
    (-0.01, 0.06),
    (-0.35, 0.02),
    (0.40, 0.00),
    (0.17, 0.04),
    (-0.37, 0.10),
    (-0.12, 0.12),
    (0.07, -0.05),
    (0.37, 0.23),
    (-0.43, 0.01),
    (-0.36, -0.17),
    (0.36, -0.02),
    (-0.32, 0.03),
    (-0.40, 0.07),
    (0.43, 0.07),
    (-0.10, 0.03),
    (-0.45, 0.05),
    (0.42, 0.09),
    (0.16, 0.01),
    (-0.55, 0.04),
]


def jump(
    kp=30.0,
    key=None,
    lag=None,
    vx=0.0,
    line=0.0,
    rattle=False,
    roll=0.0,
    cfg=None,
    trace=None,
    acc=False,
    jk=False,
    stick=None,
):
    """One jump of the runtime's own plan; key = (phase, 'down' | 'up' | 'stick' | 'estop' | 'jump') pressed when
    that phase starts.
    jk = the jump comes from the pad's jump key instead (run.py --jump-key kp), pressed so that the push is where the
    plan's would be; stick = (vx m/s, wz rad/s) held from 1.5 s before the press to 0.8 s after the push;
    key = ('w', ...) = pressed 0.3 s after the jump key, while the robot goes down."""
    """line = speed (rad/s) at which the hip motors' torque has dropped to zero (0 = 3 N m at any speed);
    rattle = inject asymmetric hip torque noise in flight. roll = N m on the body for the first 60 ms
    in the air (it lands on one wheel first); cfg = config values for this jump."""
    kw = dict(lag=dict(hip_tau=lag[0], hip_vel=lag[1])) if lag else {}
    old = {k: getattr(C, k) for k in (cfg or {})}
    for k, v in (cfg or {}).items():
        setattr(C, k, v)
    try:
        return jump_1(kp, key, vx, line, rattle, roll, trace, kw, cfg, acc, jk, stick)
    finally:
        for k, v in old.items():
            setattr(C, k, v)


def jump_1(kp, key, vx, line, rattle, roll, trace, kw, cfg=None, acc=False, jk=False, stick=None):
    r = T.Rig(spec.NpPolicy(POLICY), build="skeleton", d_cmd=0.007, **kw)
    ctl, sim = r.ctl, r.sim
    m = sim.m
    ctl.auto_trim, ctl.v_amax = True, spec.V_AMAX                      # run.py's defaults for this network
    ctl.fric, ctl.fric_w = (spec.FRIC_TAU, spec.FRIC_EPS, spec.FRIC_HZ), spec.FRIC_W
    ht = hip_table()
    ctl.hip_tab = ([float(x) for x in ht[0]], [float(x) for x in ht[1]])
    if jk:
        ctl.jkey_kp, ctl.padmap = kp, dict(ctl.padmap, jump=JUMP_KEY)
    else:
        ctl.thrust, ctl.jump, ctl.jump_vx = [kp], True, [vx]
    t_push = C.THRUST_T0 + C.THRUST_WAIT
    t_press = t_push - (spec.H_STAND - C.H_LO) / C.H_RATE - C.JKEY_SETTLE
    for n in ("wheel_l", "wheel_r"):                                    # the robot as measured
        m.dof_frictionloss[m.jnt_dofadr[m.joint(n).id]] = 0.011
    for n in ("hip_l", "hip_r"):
        d = m.jnt_dofadr[m.joint(n).id]
        m.dof_frictionloss[d], m.dof_solref[d], m.dof_solimp[d, 0:2] = 0.12, [0.002, 1.0], [0.99, 0.999]
    b = m.body("base_link").id
    m.body_mass[b] *= 1.3
    m.body_inertia[b] *= 1.3
    mujoco.mj_setConst(m, sim.d)
    wid = [m.body(n).id for n in ("wheel_l", "wheel_r")]

    def with_line(mo):
        torque = mo.torque

        def limited(t, q, dq):
            out = torque(t, q, dq)
            lim = 3.0 * max(0.0, 1.0 - abs(dq) / line) if out * dq > 0 else 3.0
            if abs(out) > lim:
                out = math.copysign(lim, out)
                mo.tau_m = mo.sign * out
            return out
        mo.torque = limited
    for mo in sim.bus.motors.values():
        if line and mo.kind == "hip":
            with_line(mo)
    if acc:                                                             # run.py --imu-accel
        ctl.acc_on = True
        ctl.imu.configure(outputs="gyro,quat,accel", interval_ms=C.IMU_INTERVAL_MS)
    T.start_sequence(r)
    st = dict(
        pushes=0,
        ph_prev=0,
        jk=None,
        stick=0,
        z0=None,
        up=0.0,
        phases=set(),
        pressed=None,
        air_ticks=0,
        early=0,
        late=0,
        stop=9.0,
        tau=0.0,
        k=0,
        t_up=None,
        dz=None,
    )

    sense = ctl.sense
    ext = sim.ext = np.zeros((m.nbody, 6))                           # added to xfrc_applied every step

    def sense_kept(now):
        x = st["s"] = sense(now)
        z = [sim.d.xpos[w][2] for w in wid]
        up = st["z0"] is not None and ctl.jump_ph >= 2 and min(z) - st["z0"] > 0.001
        if up and rattle:
            x["tau"]["hip_l"], x["tau"]["hip_r"] = -RATTLE[st["k"] % len(RATTLE)][0], -RATTLE[st["k"] % len(RATTLE)][1]
            st["k"] += 1
        if up and st["t_up"] is None:
            st["t_up"] = now
        ext[b, 3] = roll if up and now - st["t_up"] < 0.06 else 0.0
        if st["t_up"] is not None and st["dz"] is None and not up and now - st["t_up"] > 0.05:
            st["dz"] = 1000 * abs(z[0] - z[1])                           # one wheel above the other at the first touch
        return x
    ctl.sense = sense_kept

    def press_key(k):
        if k == "stick":
            r.pad.hold(PAD["deadman"])
        else:
            r.pad.press(JUMP_KEY if k == "jump" else PAD[dict(down="h_down", up="h_up", estop="estop")[k]])

    def on_tick(c):
        r.on_tick(c)
        z = min(sim.d.xpos[w][2] for w in wid)
        if jk and c.state == control.RUN:
            t = c.clock() - r.t_run
            if stick and st["stick"] == 0 and t >= t_press - 1.5:
                st["stick"] = 1
                r.pad.hold(PAD["deadman"])
                r.pad.set_axis(PAD["vx_axis"], PAD["vx_sign"] * stick[0] / C.VX_LIM)
                r.pad.set_axis(PAD["wz_axis"], PAD["wz_sign"] * stick[1] / C.WZ_LIM)
            if st["stick"] == 1 and t >= t_push + 0.8:
                st["stick"] = 2
                r.pad.hold(PAD["deadman"], False)
                r.pad.set_axis(PAD["vx_axis"], 0.0)
                r.pad.set_axis(PAD["wz_axis"], 0.0)
            if st["jk"] is None and t >= t_press:
                st["jk"] = c.clock()
                r.pad.press(JUMP_KEY)
            if key and key[0] == "w" and st["pressed"] is None and st["jk"] is not None and c.clock() - st["jk"] >= 0.3:
                st["pressed"] = c.clock()
                press_key(key[1])
        if c.jump_ph == 1 and st["ph_prev"] != 1:
            st["pushes"] += 1
        st["ph_prev"] = c.jump_ph
        if (
            c.state == control.RUN
            and c.jump_ph == 0
            and st["z0"] is None
            and c.clock() - r.t_run > C.THRUST_T0 + C.THRUST_WAIT - 0.5
        ):
            st["z0"] = z
        if trace is not None and st["z0"] is not None and (c.jump_ph or trace):
            x = st["s"]
            trace.append(
                (
                    c.clock(),
                    c.jump_ph,
                    int(c.air),
                    -(x["tau"]["hip_l"] + x["tau"]["hip_r"]),
                    0.5 * (x["hip"][0] + x["hip"][1]),
                    c.hip_of(c.cmd[2]),
                    x["dhip"][0] + x["dhip"][1],
                    1000 * (z - st["z0"]),
                    c.hip_kp,
                    sim.tilt_deg(),
                )
            )
        if c.jump_ph:
            st["phases"].add(c.jump_ph)
            up = z - st["z0"]
            st["up"] = max(st["up"], up)
            if up > 0.001:
                st["air_ticks"] += 1
                if not c.air and 3 <= c.jump_ph <= 5:  # the runtime says "landed", the wheels are in the air
                    st["early"] += 1
            elif c.air and c.jump_ph >= 3 and st["air_ticks"]:           # ... "in the air", the wheels are down
                st["late"] += 1
            st["stop"] = min(st["stop"], min(st["s"]["hip"]) - spec.HIP_LO)
            if c.jump_ph in (3, 4, 5) and up > 0.001:
                st["tau"] = max(st["tau"], abs(st["s"]["tau"]["hip_l"]), abs(st["s"]["tau"]["hip_r"]))
            if key and st["pressed"] is None and c.jump_ph == key[0]:
                st["pressed"] = c.clock()
                press_key(key[1])
    control.run_loop(ctl, sim.sleep_until, t_end=1.6 + C.THRUST_T0 + C.THRUST_WAIT + 4.0, on_tick=on_tick)
    L = r.log.array().astype(float)
    a = L[:, [control.COLUMNS.index("acc%d" % i) for i in range(3)]]
    read = None  # (mm, s in the air) as jump_fit reads them from the log
    if acc:
        import contextlib
        import io
        with contextlib.redirect_stdout(io.StringIO()):
            rows = jump_fit.jumps(L, list(control.COLUMNS))
        read = (rows[0].get("ff_clr", math.nan), rows[0].get("ff_air", math.nan)) if rows else (math.nan, math.nan)
    return dict(
        jk=jk,
        stick=stick,
        pushes=st["pushes"],
        acc=acc,
        acc_read=read,
        acc_nan=bool(np.isnan(a).all()),
        cfg=cfg,
        kp=kp,
        key=key,
        lag=kw.get("lag") and (kw["lag"]["hip_tau"], kw["lag"]["hip_vel"]),
        vx=vx,
        line=line,
        rattle=rattle,
        roll=roll,
        dz=st["dz"] or 0.0,
        late=st["late"] / C.IO_HZ,
        stop=st["stop"],
        tau=st["tau"],
        up=1000 * st["up"],
        phases=sorted(st["phases"]),
        pressed=st["pressed"] is not None,
        air=st["air_ticks"] / C.IO_HZ,
        early=st["early"] / C.IO_HZ,
        state=ctl.state,
        trips=[str(t)[:60] for t in ctl.trips],
        tilt=sim.tilt_deg(),
        motors=r.motors_on(),
        h=float(ctl.cmd[2]),
    )


CASES = (
    [
        dict(),
        dict(kp=6.0),
        dict(kp=3.0),
        dict(kp=3.5),
        dict(vx=0.3),
        dict(line=42.0),
        dict(kp=4.0, line=42.0),
        dict(lag=(0.0025, 0.003)),
        dict(kp=6.0, lag=(0.0025, 0.003)),
        dict(rattle=True),
        dict(kp=6.0, rattle=True),
        dict(roll=0.05),
        dict(roll=-0.05),
        dict(kp=6.0, roll=0.1),
        dict(key=(4, "estop")),
        dict(cfg=dict(JUMP_V_K=0.085)),
        dict(kp=6.0, cfg=dict(JUMP_V_K=0.085)),
        dict(kp=6.0, roll=0.1, cfg=dict(JUMP_V_K=0.085)),
        dict(kp=6.0, cfg=dict(JUMP_V_K=0.05)),
        dict(kp=4.5),
        dict(kp=5.0),
        dict(kp=5.0, roll=0.1),
        dict(acc=True),
        dict(kp=6.0, acc=True),
    ]
    + [dict(key=(p, k)) for p in (1, 2, 3, 4, 5, 6) for k in ("down", "up")]
    + [dict(key=(p, "stick")) for p in (1, 3, 4, 5)]
)
# the pad's jump key (run.py --jump-key): standing, driving, turning; every pad key in every phase of it
CASES += (
    [
        dict(jk=True),
        dict(jk=True, kp=6.0),
        dict(jk=True, kp=10.0, stick=(0.3, 0.0)),
        dict(jk=True, kp=6.0, stick=(0.15, 0.0)),
        dict(jk=True, kp=10.0, stick=(-0.2, 0.0)),
        dict(jk=True, kp=10.0, stick=(0.0, 0.6)),
        dict(jk=True, kp=10.0, stick=(0.3, 0.5)),
        dict(jk=True, key=(4, "estop")),
        dict(jk=True, key=("w", "estop")),
    ]
    + [dict(jk=True, key=(p, k)) for p in (1, 2, 3, 4, 5, 6) for k in ("jump", "down", "up")]
    + [dict(jk=True, key=(p, "stick")) for p in (1, 3, 4, 5)]
    + [dict(jk=True, key=("w", k)) for k in ("down", "up", "jump", "stick")]
)


def run(kw):
    return jump(**kw)


def sum_only(kw):
    """Negative control. A combined load threshold alone should detect a false landing under vibration."""
    return jump(cfg=dict(AIR_LOAD_EACH=-9.0), **kw)


def show(args):
    """python tests/cases/test_jump.py show kp=3 lag=5:6 key=4:down - one jump, tick by tick"""
    kw = {}
    for x in args:
        k, v = x.split("=")
        if k.isupper():
            kw.setdefault("cfg", {})[k] = float(v)
            continue
        kw[k] = (
            float(v)
            if k in ("kp", "vx", "line", "roll")
            else bool(int(v))
            if k == "rattle"
            else tuple(0.001 * float(y) for y in v.split(":"))
            if k == "lag"
            else (int(v.split(":")[0]), v.split(":")[1])
        )
    tr = []
    q = jump(trace=tr, **kw)
    print("   t ms  ph air  load N m   hip   target  dhip sum  wheels mm  kp  tilt")
    t0 = tr[0][0]
    for r in tr:
        if r[0] - t0 < 1.2:
            print(
                "  %5.0f   %d  %d   %+6.2f  %+.3f  %+.3f   %+6.1f    %6.1f  %4.1f %5.1f"
                % ((1000 * (r[0] - t0),) + r[1:])
            )
    print(q)


def main():
    assert os.path.exists(POLICY), "no %s" % POLICY
    if sys.argv[1:2] == ["show"]:
        return show(sys.argv[2:])
    with multiprocessing.Pool(min(len(CASES), max(2, (os.cpu_count() or 4) // 2))) as pool:
        res = pool.map(run, CASES)
        negative = pool.map(sum_only, [dict(rattle=True)])
    fails = []
    for kw, q in zip(CASES, res):
        name = (
            "kp %g%s%s%s%s%s%s%s%s"
            % (
                q["kp"],
                ", accelerometer logged" if q["acc"] else "",
                ", flight expected x%.2f" % (q["cfg"]["JUMP_V_K"] / 0.065) if q["cfg"] else "",
                ", motor torque gone at %g rad/s" % q["line"] if q["line"] else "",
                ", simulated hip torque vibration" if q["rattle"] else "",
                ", lands one wheel %.0f mm first" % q["dz"] if q["roll"] else "",
                ", forward %.1f m/s" % q["vx"] if q["vx"] else "",
                ", hip drive lag %g / %g ms" % (1000 * q["lag"][0], 1000 * q["lag"][1]) if q["lag"] else "",
                (
                    ", pad %s %s"
                    % (q["key"][1], "while it goes down" if q["key"][0] == "w" else "in phase %d" % q["key"][0])
                )
                if q["key"]
                else "",
            )
            + (", by the jump key" if q["jk"] else "")
            + (", stick %+.2f m/s %+.1f rad/s" % q["stick"] if q["stick"] else "")
        )
        stands = q["state"] == control.RUN and not q["trips"] and q["tilt"] < 15.0
        bad = []
        cancel = bool(q["jk"] and q["key"] and q["key"][0] == "w" and q["key"][1] in ("down", "up"))
        if q["key"] and not q["pressed"]:
            bad.append("the phase never came")
        if q["key"] and q["key"][1] == "estop":
            if q["state"] == control.RUN or q["motors"] or not any("e-stop" in t for t in q["trips"]):
                bad.append(
                    "e-stop did not switch the motors off: state %s, on %s, %s" % (q["state"], q["motors"], q["trips"])
                )
        else:
            if not stands:
                bad.append("does not stand: state %s, tilt %.0f deg, %s" % (q["state"], q["tilt"], q["trips"]))
            if q["late"] > LATE:
                bad.append("the runtime had it in the air %.0f ms after the wheels were down" % (1000 * q["late"]))
            if q["early"] > EARLY:
                bad.append("the runtime had it landed %.0f ms before the wheels were down" % (1000 * q["early"]))
            if q["acc"]:
                if not abs(q["acc_read"][0] - q["up"]) <= max(ACC_MM, ACC_PART * q["up"]):
                    bad.append(
                        "jump_fit computes %.0f mm from the free flight, the wheels were %.0f mm up"
                        % (q["acc_read"][0], q["up"])
                    )
            elif not q["acc_nan"]:
                bad.append("accelerometer columns filled without --imu-accel")
            if q["jk"] and not cancel and q["pushes"] != 1:
                bad.append("%d pushes for one press of the jump key" % q["pushes"])
            if cancel:
                if q["phases"] or abs(q["h"] - spec.H_STAND) > 1e-6:
                    bad.append(
                        "a height button while it went down did not cancel the jump: phases %s, height command %.3f"
                        % (q["phases"], q["h"])
                    )
            elif q["kp"] <= 5.0:
                if q["kp"] <= 3.0 and 3 in q["phases"]:
                    bad.append("legs pulled up in a hop of %.1f mm: phases %s" % (q["up"], q["phases"]))
            else:
                if q["up"] < UP:
                    bad.append("wheels only %.0f mm off the ground" % q["up"])
                if not {3, 4, 5}.issubset(q["phases"]):
                    bad.append("legs not up and down in the air: phases %s" % q["phases"])
                if not ({6, 7} & set(q["phases"])):
                    bad.append("no squat seen at the landing: phases %s" % q["phases"])
        print(
            "  %-4s %-58s wheels %3.0f mm up, %3.0f ms in the air (flag off %2.0f ms early, %2.0f late), phases %s, "
            "tilt %.1f deg at the end, height command %.3f%s"
            % (
                "FAIL" if bad else "ok",
                name,
                q["up"],
                1000 * q["air"],
                1000 * q["early"],
                1000 * q["late"],
                "".join(str(p) for p in q["phases"]),
                q["tilt"],
                q["h"],
                (" | " + "; ".join(bad)) if bad else "",
            )
            + (
                " | jump_fit from the free flight: %.0f mm, %.0f ms" % (q["acc_read"][0], 1000 * q["acc_read"][1])
                if q["acc"]
                else ""
            )
        )
        if bad:
            fails.append(name)
    n = sum(q["early"] > EARLY for q in negative)
    print("  %-4s vibration triggers a false landing with summed hip loads alone: flag off %s ms early" % (
        "ok" if n == len(negative) else "FAIL", " / ".join("%.0f" % (1000 * q["early"]) for q in negative)))
    if n < len(negative):
        fails.append("false landing not caught")
    if fails:
        print("JUMP TEST FAILED: %s" % "; ".join(fails))
        sys.exit(1)
    print(
        "JUMP OK: %d scenarios covering controls, emergency stop, lag, weak thrust, vibration and uneven landings"
        % len(CASES)
    )


if __name__ == "__main__":
    main()
