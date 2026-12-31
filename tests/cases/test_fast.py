"""The stick's speed range (run.py --vx-lim / --vx-acc / --a-lat, control.set_speed_range) with the policy trained
for it
(models/v12c: commands -1..2 m/s, ramps 1..2.5 m/s2, turns within 2 m/s2 sideways) on the simulator, set up as run.py
sets the robot up (friction compensation + its turning part, speed follower, adapting trim) on a robot-like model
(wheel friction 0.011 N m, hip friction 0.12 N m, body mass x 1.3 - as test_jump.py):
  full stick 2.0 forward / 1.0 backward, ramp 2 -> reaches it, stops when the stick is let go, turns at speed, takes
  full forward -> full backward, on grip 0.9 and on 0.4; the follower is raised with the ramp; the turn command is
  limited at speed; the default range stays at 0.3 m/s.
  The jump key: refused at speed (command or measured); pressed standing followed immediately by a stick input ->
  the command stays within JKEY_V_MAX until the
  jump is over, the robot lands and only then speeds up.
  The jump key with a raised limit (run.py --jump-vmax): at a steady 0.6 / 1.0 m/s it jumps, lands and drives on;
  the stick moved after the key (let go, or pushed after a key pressed standing): the jump is called off and the stop is
  the usual one; pushed by hand while it waits: the push waits until max - min of the measured speed over 0.4 s is
  small again; backward at speed: refused. No data from the pad after the key: no jump, with the default limit and
  with a raised one.
"Stops in" = the farthest point after the stick is let go (what decides whether it hits the wall), not where it is 4 s
later (it rolls back from there). The limits below are this test's own (about 1.3 x what the simulator shows)."""
import os
import sys

import mujoco
import numpy as np

from microchick.paths import ROOT

from microchick.control import config as C
from microchick.control import controller as control
from microchick.simulation import checks as T
from microchick.policy import spec

from microchick.policy.teacher import hip_table

PAD = T.PAD
JUMP_KEY = 999
FAILS = []
F, B = PAD["vx_sign"] * 1.0, -PAD["vx_sign"] * 1.0


def check(ok, what):
    print("  %-4s %s" % ("ok" if ok else "FAIL", what))
    if not ok:
        FAILS.append(what)


def rig(fast, mu=0.9, policy="v12c", expo=0.0):
    r = T.Rig(spec.NpPolicy(os.path.join(ROOT, "models/%s/policy.npz" % policy)), build="skeleton", d_cmd=0.007)
    c, m = r.ctl, r.sim.m
    c.auto_trim, c.v_amax = True, spec.V_AMAX                          # run.py's defaults for a v9-profile network
    c.fric, c.fric_w = (spec.FRIC_TAU, spec.FRIC_EPS, spec.FRIC_HZ), spec.FRIC_W
    ht = hip_table()
    c.hip_tab = ([float(x) for x in ht[0]], [float(x) for x in ht[1]])
    c.jkey_kp, c.padmap = 10.0, dict(c.padmap, jump=JUMP_KEY)          # as the default RL mode: --jump-key 10
    if fast:
        c.set_speed_range(fast[0], fast[1], 2.0, 2.0, expo)
    for n in ("wheel_l", "wheel_r"):                                   # the robot as measured
        m.dof_frictionloss[m.jnt_dofadr[m.joint(n).id]] = 0.011
    for n in ("hip_l", "hip_r"):
        d = m.jnt_dofadr[m.joint(n).id]
        m.dof_frictionloss[d], m.dof_solref[d], m.dof_solimp[d, 0:2] = 0.12, [0.002, 1.0], [0.99, 0.999]
    b = m.body("base_link").id
    m.body_mass[b] *= 1.3
    m.body_inertia[b] *= 1.3
    mujoco.mj_setConst(m, r.sim.d)
    for g in ("floor", "c_wheel_l", "c_wheel_r"):
        m.geom_friction[m.geom(g).id, 0] = mu
    return r


def go(r, t_end):
    """-> samples (t, v, wz, height, tilt), and per tick (t, speed command, a jump under way)."""
    ticks = []

    def tick(c):
        r.on_tick(c)
        ticks.append((r.clock(), c.cmd[0], bool(c.jkey_ph or c.jump_ph or c.air)))
    r.script.sort(key=lambda x: x[0])
    control.run_loop(r.ctl, r.sim.sleep_until, t_end=t_end, on_tick=tick)
    return np.array(r.samples), np.array(ticks, dtype=float)


def drive(label, fast=(2.0, 1.0), mu=0.9, anchor=True):
    print(label)
    r = rig(fast, mu)
    c, p = r.ctl, r.pad
    c.stop_anchor = anchor
    T.start_sequence(r)
    cmds = []
    r.at(3.0, lambda: (p.hold(PAD["deadman"]), p.set_axis(PAD["vx_axis"], F)))
    r.at(8.0, lambda: p.set_axis(PAD["vx_axis"], 0.0))
    r.at(12.0, lambda: p.set_axis(PAD["vx_axis"], B))
    r.at(16.0, lambda: p.set_axis(PAD["vx_axis"], 0.0))
    r.at(20.0, lambda: (p.set_axis(PAD["vx_axis"], F), p.set_axis(PAD["wz_axis"], PAD["wz_sign"] * 1.0)))
    r.at(24.9, lambda: cmds.append(list(c.cmd)))
    r.at(25.0, lambda: (p.set_axis(PAD["vx_axis"], 0.0), p.set_axis(PAD["wz_axis"], 0.0)))
    r.at(29.0, lambda: p.set_axis(PAD["vx_axis"], F))
    r.at(33.0, lambda: p.set_axis(PAD["vx_axis"], B))
    r.at(36.0, lambda: p.set_axis(PAD["vx_axis"], 0.0))
    S, _ = go(r, 41.0)
    t = S[:, 0]
    xs = np.cumsum(S[:, 1]) * np.median(np.diff(t))
    def x_at(a):
        return float(xs[min(np.searchsorted(t, a), len(xs) - 1)])
    def win(a, b, col):
        return S[(t >= a) & (t < b), col]
    def far(a, b, f):
        return float(f(xs[(t >= a) & (t < b)]) - x_at(a))

    o = dict(
        v_f=win(6.5, 8.0, 1).mean(),
        stop_f=far(8.0, 12.0, np.max),
        rest_f=x_at(12.0) - x_at(8.0),
        v_b=win(14.5, 16.0, 1).mean(),
        stop_b=far(16.0, 20.0, np.min),
        v_turn=win(23.5, 25.0, 1).mean(),
        wz=win(23.5, 25.0, 2).mean(),
        rev=far(33.0, 36.0, np.max),
        tilt=S[t > 1.7, 4].max(),
        cmd=cmds[0],
        end=abs(win(40.0, 41.0, 1)).max(),
        back=abs(win(11.5, 12.0, 1)).max(),
    )
    return r, o, [str(x) for x in r.out]


def jump(label, fast, wait, mu=0.9, moving=False, kind="fwd", policy="v12c"):
    """The jump key pressed standing, the stick full forward `wait` s later; or (moving) full stick first, let go,
    and the
    key as soon as the command is under JKEY_V_MAX (the robot still rolls faster)."""
    print(label)
    r = rig(fast, mu, policy)
    p = r.pad
    T.start_sequence(r)
    if kind == "release":                           # driving at the full stick, key, stick let go `wait` later
        r.at(3.0, lambda: (p.hold(PAD["deadman"]), p.set_axis(PAD["vx_axis"], F)))
        r.at(5.5, lambda: p.press(JUMP_KEY))
        r.at(5.5 + wait, lambda: p.set_axis(PAD["vx_axis"], 0.0))
    elif moving:
        r.at(3.0, lambda: (p.hold(PAD["deadman"]), p.set_axis(PAD["vx_axis"], F)))
        r.at(6.0, lambda: p.set_axis(PAD["vx_axis"], 0.0))
        r.at(6.0 + (fast[0] - C.JKEY_V_MAX) / 2.0 + 0.03, lambda: p.press(JUMP_KEY))
    else:
        r.at(3.0, lambda: p.press(JUMP_KEY))
        r.at(3.0 + wait, lambda: (p.hold(PAD["deadman"]), p.set_axis(PAD["vx_axis"], B if kind == "back" else F)))
    S, K = go(r, 11.0)
    said = [str(x) for x in r.out]
    j = K[:, 2] > 0
    return (
        r,
        dict(
            cmd_j=float(np.abs(K[j, 1]).max()) if j.any() else 0.0,
            t_j=float(j.sum()) / C.IO_HZ,
            v_end=float(S[S[:, 0] > 10.0, 1].mean()),
            tilt=float(S[S[:, 0] > 1.7, 4].max()),
        ),
        said,
    )


def jump_at(label, vmax, mu, kind, wait=0.0, key=True, policy="v12c"):
    """run.py --jump-vmax VMAX, full stick = VMAX (None: the default range and limit): the key at a steady speed
    (steady),
    the stick let go `wait` s after the key (release), the key pressed standing and the full stick `wait` s later
    (standfwd), the key driving backward (backward), the pad's data gone `wait` s after the key (stale), the robot
    pushed
    by 0.2 m/s `wait` s after it (kick)."""
    print(label)
    r = rig((vmax, vmax) if vmax else None, mu, policy)
    c, p = r.ctl, r.pad
    if vmax:
        c.jkey_vmax = vmax
    T.start_sequence(r)
    t0 = 7.0
    if kind == "standfwd":
        r.at(t0 + wait, lambda: (p.hold(PAD["deadman"]), p.set_axis(PAD["vx_axis"], F)))
    else:
        r.at(3.0, lambda: (p.hold(PAD["deadman"]), p.set_axis(PAD["vx_axis"], B if kind == "backward" else F)))
        if kind == "release":
            r.at(t0 + wait, lambda: p.set_axis(PAD["vx_axis"], 0.0))
        if kind == "stale":                              # what the web pad shows after 0.3 s without a packet
            r.at(t0 + wait, lambda: setattr(p, "stale", True))
        if kind == "kick":
            r.at(t0 + wait, lambda: r.sim.kick([0.2, 0.0]))
    if key:
        r.at(t0, lambda: p.press(JUMP_KEY))
    S, K = go(r, t0 + 6.0)
    said = [str(x) for x in r.out]
    push = [x for x in said if "jump key: push" in x]
    tp = float(push[0].split()[0]) if push else float("nan")
    j = (K[:, 2] > 0) & (K[:, 0] > t0)
    t = S[:, 0]
    xs = np.cumsum(S[:, 1]) * np.median(np.diff(t))
    a = t >= t0 + wait
    return (
        r,
        dict(
            tp=tp - t0,
            v_push=float(S[(t > tp - 0.1) & (t <= tp), 1].mean()) if push else float("nan"),
            v_end=float(S[t > t0 + 5.0, 1].mean()),
            tilt=float(S[t > t0, 4].max()),
            cmd_j=float(K[j, 1].max()) if j.any() else 0.0,
            span=float(push[0].split("speed within ")[1].split()[0]) if push else float("nan"),
            stop=float(xs[a].max() - xs[a][0]),
            h_end=float(c.cmd[2]),
        ),
        said,
    )


def same_tick(mu, n_off=None):
    """Jump key at a steady 1.0 m/s (limit raised); n_off: the stick is let go so that the tick n_off is the first
    to see
    it (the pad's packet arrives right before that tick's command). -> rig, the ticks in which a push began, notes."""
    r = rig((1.0, 1.0), mu)
    c, p = r.ctl, r.pad
    c.jkey_vmax = 1.0
    T.start_sequence(r)
    r.at(3.0, lambda: (p.hold(PAD["deadman"]), p.set_axis(PAD["vx_axis"], F)))
    r.at(7.0, lambda: p.press(JUMP_KEY))
    began, inner = [], c.drive_command

    def drive_command():
        if c.n_tick == n_off:
            p.set_axis(PAD["vx_axis"], 0.0)
        ph = c.jkey_ph
        inner()
        if ph == 1 and c.jkey_ph == 2:
            began.append(c.n_tick)
    c.drive_command = drive_command
    go(r, 13.0)
    return r, began, [str(x) for x in r.out]


def late_angles(on, limit, late=True, t_end=10.0):
    """Simulate a 2.0 m/s command with alternating wheel sample offsets (0.55 ms early / late, 1.2 times
    a second one tick late), run.py --late-wheel-angles on or off, the wheel speed limit at `limit` rad/s. -> why /
    t / w / tilt: the
    trip, its time, the true wheel speed and the tilt then; v: speed over the last 3 s; cap: the largest speed the
    wheel torque's limit was
    asked for over the true one, while fast; n: late angles while fast."""
    r = rig((2.0, 1.0))
    c, p, d = r.ctl, r.pad, r.sim.d
    c.late_ok = on
    miss = np.random.default_rng(1).random(int(t_end * C.IO_HZ) + 2) < 1.2 / C.IO_HZ
    dof = [r.sim.jv[n] for n in ("wheel_l", "wheel_r")]
    joint, cap, keep = r.sim.joint, spec.wheel_cap_1, C.WHEEL_SPEED_MAX
    def true():
        return float(np.abs(d.qvel[dof]).max())
    asked, seen = [], []

    def sampled(name):
        q, w = joint(name)
        k = int(r.sim.clock() * C.IO_HZ)
        return (
            (q - w * (0.005 if miss[k] else 0.00055 if k % 2 else -0.00055), w) if name.startswith("wheel") else (q, w)
        )

    def cap_1(tau, w):
        if true() > 50.0:
            asked.append(abs(w) / true())
        return cap(tau, w)

    def tick(cc):
        r.on_tick(cc)
        if cc.state == control.RUN:
            seen[:] = [r.clock(), true(), r.sim.tilt_deg()]
    if late:
        r.sim.joint = sampled
    T.start_sequence(r)
    r.at(3.0, lambda: (p.hold(PAD["deadman"]), p.set_axis(PAD["vx_axis"], F)))
    r.script.sort(key=lambda x: x[0])
    C.WHEEL_SPEED_MAX, spec.wheel_cap_1 = limit, cap_1
    try:
        control.run_loop(c, r.sim.sleep_until, t_end=t_end, on_tick=tick)
    finally:
        C.WHEEL_SPEED_MAX, spec.wheel_cap_1 = keep, cap
    S = np.array(r.samples)
    return dict(
        why=str(c.trips[0][1]) if c.trips else "" if c.state == control.RUN else c.state,
        t=seen[0],
        w=seen[1],
        tilt=seen[2],
        v=float(S[S[:, 0] > t_end - 3.0, 1].mean()),
        cap=max(asked, default=0.0),
        n=int(miss[int(4.5 * C.IO_HZ) : int(t_end * C.IO_HZ)].sum()),
    )


def late_tick(on, limit, delay=0.0042, at=7.0, t_end=10.0):
    """Test a delayed control tick with alternating wheel sample offsets of 0.55 ms.

    Apply the wheel speed limit in rad/s. A repeated feedback frame must not
    count as a second independent overspeed sample. Return the trip cause,
    wheel speed, tilt, steady speed, peak estimated speed and maximum delay."""
    r = rig((2.0, 1.0))
    c, p, d = r.ctl, r.pad, r.sim.d
    c.late_ok = on
    dof = [r.sim.jv[n] for n in ("wheel_l", "wheel_r")]
    joint = r.sim.joint
    def true():
        return float(np.abs(d.qvel[dof]).max())
    seen, dmax, lmax = [], [0.0], [0.0]

    def sampled(name):
        q, w = joint(name)
        k = int(r.sim.clock() * C.IO_HZ)
        return (q - w * (0.00055 if k % 2 else -0.00055), w) if name.startswith("wheel") else (q, w)
    r.sim.joint = sampled
    sleeper, once = r.sim.sleep_until, [True]

    def sleep_until(t):
        if once[0] and t >= at:
            once[0] = False
            sleeper(t + delay)
        else:
            sleeper(t)

    def tick(cc):
        r.on_tick(cc)
        lmax[0] = max(lmax[0], cc.max_late)
        if cc.state == control.RUN:
            seen[:] = [r.clock(), true(), r.sim.tilt_deg()]
            if r.clock() > 4.5:
                dmax[0] = max(dmax[0], abs(cc.s_last["dwhl"][0]), abs(cc.s_last["dwhl"][1]))
    T.start_sequence(r)
    r.at(3.0, lambda: (p.hold(PAD["deadman"]), p.set_axis(PAD["vx_axis"], F)))
    r.script.sort(key=lambda x: x[0])
    keep = C.WHEEL_SPEED_MAX
    C.WHEEL_SPEED_MAX = limit
    try:
        control.run_loop(c, sleep_until, t_end=t_end, on_tick=tick)
    finally:
        C.WHEEL_SPEED_MAX = keep
    S = np.array(r.samples)
    return dict(
        why=str(c.trips[0][1]) if c.trips else "" if c.state == control.RUN else c.state,
        t=seen[0],
        w=seen[1],
        tilt=seen[2],
        v=float(S[S[:, 0] > t_end - 3.0, 1].mean()),
        dmax=dmax[0],
        late=lmax[0],
    )


def main():
    # Change stick position during the default policy's jump preparation.
    for kind, wait, mu in (
        ("fwd", 0.5, 0.9),
        ("fwd", 0.7, 0.4),
        ("back", 0.5, 0.9),
        ("back", 0.8, 0.9),
        ("release", 0.4, 0.9),
        ("release", 0.6, 0.4),
    ):
        r, o, said = jump(
            "v9a, 0.3 m/s (default): jump key, stick %s %.1f s later, grip %.1f" % (kind, wait, mu),
            None,
            wait,
            mu=mu,
            kind=kind,
            policy="v9a",
        )
        c = r.ctl
        check(
            c.state == control.RUN and not c.trips,
            "RUN to the end, no trip (%s %s)" % (c.state, [w[:40] for _, w in c.trips]),
        )
        check(
            any("jump key: push" in x for x in said) and any("jump key: over" in x for x in said),
            "it jumped and landed (%.1f s under way)" % o["t_j"],
        )
        check(o["tilt"] < 30.0, "tilt %.0f deg at most; %.2f m/s at the end" % (o["tilt"], o["v_end"]))
    r = rig(None)
    c, p = r.ctl, r.pad
    T.start_sequence(r)
    r.at(3.0, lambda: p.press(JUMP_KEY))
    for i in range(12):                                # a stick that never holds still: no push, the height comes back
        r.at(3.2 + 0.4 * i, lambda i=i: (p.hold(PAD["deadman"]), p.set_axis(PAD["vx_axis"], F if i % 2 == 0 else 0.0)))
    r.at(8.0, lambda: p.set_axis(PAD["vx_axis"], 0.0))
    S, K = go(r, 10.0)
    said = [str(x) for x in r.out]
    print("jump key, then the stick on and off every 0.4 s")
    check(
        c.state == control.RUN
        and not c.trips
        and not any("jump key: push" in x for x in said)
        and any("did not hold still" in x for x in said)
        and abs(c.cmd[2] - S[S[:, 0] < 2.9, 3][-1]) < 0.02
        and not c.jkey_ph,
        "no push, given up after %.0f s, height back (%s)"
        % (C.JKEY_MAX, [x[x.find("jump key") :][:50] for x in said if "jump key" in x]),
    )

    for mu in (0.9, 0.4):
        r, o, said = drive("full stick 2.0 / 1.0 m/s, ramp 2 m/s2, grip %.1f" % mu, mu=mu)
        c = r.ctl
        check(
            c.state == control.RUN and not c.trips,
            "RUN to the end, no trip (%s %s)" % (c.state, [w[:40] for _, w in c.trips]),
        )
        check(
            abs(c.v_amax - 4.0) < 1e-9 and any("speed follower raised" in x for x in said),
            "the follower went up with the ramp (%.1f m/s2)" % c.v_amax,
        )
        check(1.8 < o["v_f"] < 2.15, "forward %.2f m/s" % o["v_f"])
        check(
            0.0 < o["stop_f"] < 1.9,
            "stick let go at that speed: farthest %.2f m on (the ramp alone: 1.0), %.2f m after 4 s, "
            "still %.2f m/s then"
            % (o["stop_f"], o["rest_f"], o["back"]),
        )
        check(
            o["stop_f"] - o["rest_f"] < 0.08 and any("it stays here" in x for x in said),
            "it stays where it stopped: %.2f m back" % (o["stop_f"] - o["rest_f"]),
        )
        check(
            -1.25 < o["v_b"] < -0.9 and -1.5 < o["stop_b"] < 0.0,
            "backward %.2f m/s, farthest %.2f m on" % (o["v_b"], o["stop_b"]),
        )
        check(
            abs(o["cmd"][1]) <= 2.0 / abs(o["cmd"][0]) + 1e-6 and o["v_turn"] > 1.8 and 0.8 < abs(o["wz"]) < 1.1,
            "turning at %.2f m/s: command %.2f rad/s (limit %.2f), turns at %.2f"
            % (o["v_turn"], o["cmd"][1], 2.0 / abs(o["cmd"][0]), o["wz"]),
        )
        check(o["rev"] < 2.1, "full forward -> full backward: farthest %.2f m on" % o["rev"])
        check(o["tilt"] < 36.0, "tilt %.0f deg at most (trip at %.0f)" % (o["tilt"], C.TILT_TRIP_DEG))
        check(o["end"] < 0.25, "slow at the end: %.2f m/s" % o["end"])

    for fast in ((0.8, 0.8), (2.0, 1.0)):
        for wait in (0.1, 0.3, 0.6, 0.9):
            r, o, said = jump(
                "jump key pressed standing, full stick %.1f s later (limit %.1f m/s)" % (wait, fast[0]),
                fast,
                wait,
                mu=0.4 if wait == 0.6 else 0.9,
            )
            c = r.ctl
            check(
                c.state == control.RUN and not c.trips,
                "RUN to the end, no trip (%s %s)" % (c.state, [w[:40] for _, w in c.trips]),
            )
            check(
                any("jump key: push" in x for x in said) and any("jump key: over" in x for x in said),
                "it jumped and landed (%.1f s under way)" % o["t_j"],
            )
            check(
                o["cmd_j"] <= C.JKEY_V_MAX + 1e-6,
                "speed command during the jump %.2f m/s at most (limit %.2f)" % (o["cmd_j"], C.JKEY_V_MAX),
            )
            check(
                o["v_end"] > 0.9 * fast[0], "drives %.2f m/s after it; tilt %.0f deg at most" % (o["v_end"], o["tilt"])
            )

    r, o, said = jump(
        "jump key right after letting go at 2 m/s (command low, robot still fast)", (2.0, 1.0), 0.0, moving=True
    )
    c = r.ctl
    check(
        c.state == control.RUN and not c.trips,
        "RUN to the end, no trip (%s %s)" % (c.state, [w[:40] for _, w in c.trips]),
    )
    check(
        any("jump key: not at" in x or "jump key: given up, rolling" in x for x in said)
        and not any("jump key: push" in x for x in said),
        "no jump (%s)" % [x[10:70] for x in said if "jump key" in x],
    )

    def landed(r, said, o):
        c = r.ctl
        check(
            c.state == control.RUN and not c.trips,
            "RUN to the end, no trip (%s %s)" % (c.state, [w[:40] for _, w in c.trips]),
        )
        check(
            any("jump key: push" in x for x in said)
            and any("landed" in x for x in said)
            and any("jump key: over" in x for x in said),
            "it jumped and landed: push %.2f s after the key at %.2f m/s (speed within %.2f m/s over the last %.1f "
            "s), tilt %.0f deg at most"
            % (o["tp"], o["v_push"], o["span"], C.JKEY_VSTEADY, o["tilt"]),
        )

    def off(r, said, o, why):
        c = r.ctl
        check(
            c.state == control.RUN and not c.trips,
            "RUN to the end, no trip (%s %s)" % (c.state, [w[:40] for _, w in c.trips]),
        )
        check(
            not any("jump key: push" in x for x in said)
            and any(why in x for x in said)
            and not c.jkey_ph
            and abs(o["h_end"] - spec.H_STAND) < 1e-6,
            "no jump, height back (%s)" % [x[x.find("jump key: ") + 10 :][:60] for x in said if "jump key" in x],
        )

    for vmax, mu in ((0.6, 0.9), (1.0, 0.9), (1.0, 0.4)):
        r, o, said = jump_at(
            "jump key at a steady %.1f m/s (limit raised to %.1f), grip %.1f" % (vmax, vmax, mu), vmax, mu, "steady"
        )
        landed(r, said, o)
        check(
            abs(o["v_push"] - vmax) < C.JKEY_V_NEAR
            and o["tp"] < 1.6
            and o["span"] <= C.JKEY_DVM
            and any("push" in x and "driving" in x for x in said),
            "pushed driving, without waiting (%.2f s after the key; down + settle = 1.04)" % o["tp"],
        )
        check(o["v_end"] > 0.9 * vmax and o["tilt"] < 25.0, "drives %.2f m/s after it" % o["v_end"])
    for mu in (0.9, 0.4):  # the stick moved after the key: called off, the usual stop
        r0, o0, _ = jump_at(
            "1.0 m/s, stick let go, grip %.1f (no jump key: the usual stop)" % mu, 1.0, mu, "release", 0.5, key=False
        )
        r, o, said = jump_at("jump key at 1.0 m/s, stick let go 0.5 s later, grip %.1f" % mu, 1.0, mu, "release", 0.5)
        off(r, said, o, "the stick moved")
        check(
            o["stop"] < o0["stop"] + 0.08 and o["tilt"] < 25.0,
            "it stops as without the key: farthest %.2f m on (without: %.2f m)" % (o["stop"], o0["stop"]),
        )
        r, o, said = jump_at(
            "jump key standing, full stick (1.0 m/s) 0.4 s later, grip %.1f" % mu, 1.0, mu, "standfwd", 0.4
        )
        off(r, said, o, "the stick moved")
        check(
            o["v_end"] > 0.9 and o["tilt"] < 30.0, "it drives %.2f m/s, tilt %.0f deg at most" % (o["v_end"], o["tilt"])
        )
    for mu in (0.9, 0.4):                                # the stick let go in the very tick of the push
        print("jump key at 1.0 m/s, grip %.1f: the stick let go in the tick the push would begin" % mu)
        r, began, said = same_tick(mu)
        check(len(began) == 1, "the plain run pushes once (tick %s)" % began)
        if began:
            r, b2, said = same_tick(mu, began[0])
            c = r.ctl
            check(
                not b2
                and not any("jump key: push" in x for x in said)
                and any("the stick moved" in x for x in said)
                and not c.jkey_ph
                and c.state == control.RUN
                and not c.trips
                and abs(c.cmd[2] - spec.H_STAND) < 1e-6,
                "let go in that tick: no jump, height back, RUN (%s)"
                % [x[x.find("jump key: ") + 10 :][:50] for x in said if "jump key" in x],
            )
            r, b3, said = same_tick(mu, began[0] + 1)
            c = r.ctl
            check(b3 == began and any("landed" in x for x in said) and c.state == control.RUN and not c.trips,
                  "let go one tick later: the jump is under way and lands (RUN, no trip)")
    r, o, said = jump_at("jump key driving backward at 1.0 m/s (limit raised forward only)", 1.0, 0.9, "backward")
    c = r.ctl
    check(
        c.state == control.RUN
        and not c.trips
        and any("jump key: not at" in x for x in said)
        and not any("jump key: push" in x for x in said),
        "refused (%s)" % [x[x.find("jump key") :][:90] for x in said if "jump key" in x],
    )
    for vmax, pol in ((None, "v9a"), (1.0, "v12c")):  # the pad's data stops while the jump waits for its push
        r, o, said = jump_at(
            "jump key at %.1f m/s (%s), no data from the pad 0.5 s later"
            % (vmax or C.VX_LIM, "default" if not vmax else "limit raised"),
            vmax,
            0.9,
            "stale",
            0.5,
            policy=pol,
        )
        off(r, said, o, "no data from the pad")
    r, o, said = jump_at("jump key at 1.0 m/s, the robot pushed by 0.2 m/s 0.8 s later", 1.0, 0.9, "kick", 0.8)
    landed(r, said, o)
    check(o["span"] <= C.JKEY_DVM + 1e-9 and o["tp"] > 0.8 + C.JKEY_VSTEADY,
          "the push waited for the speed to be still again: %.2f s after the key (without the push 1.04)" % o["tp"])

    print("stick curve 0.5 at 2.0 / 1.0 m/s: half stick, then full")
    r = rig((2.0, 1.0), expo=0.5)
    c, p = r.ctl, r.pad
    T.start_sequence(r)
    r.at(3.0, lambda: (p.hold(PAD["deadman"]), p.set_axis(PAD["vx_axis"], 0.5 * F)))
    r.at(9.0, lambda: p.set_axis(PAD["vx_axis"], F))
    r.at(12.0, lambda: p.set_axis(PAD["vx_axis"], 0.5 * B))
    r.at(19.0, lambda: p.set_axis(PAD["vx_axis"], 0.0))
    S, K = go(r, 22.0)
    def vm(a_, b_):
        return float(S[(S[:, 0] >= a_) & (S[:, 0] < b_), 1].mean())
    def kc(a_):
        return float(K[np.searchsorted(K[:, 0], a_), 1])

    check(
        c.state == control.RUN and not c.trips,
        "RUN to the end, no trip (%s %s)" % (c.state, [w[:40] for _, w in c.trips]),
    )
    check(abs(kc(8.9) - 0.625) < 1e-6 and abs(kc(11.9) - 2.0) < 1e-6 and abs(kc(18.9) + 0.3125) < 1e-6,
          "commands %.3f (half stick), %.3f (full), %.4f (half back)" % (kc(8.9), kc(11.9), kc(18.9)))
        # the measured speeds, each over the last second (2 s after a change the robot is still catching up: 0.71
        # for 0.625)
    print("        by the second: " + " ".join("%.2f" % vm(a_, a_ + 1.0) for a_ in range(3, 19)))
    check(0.55 < vm(8.0, 9.0) < 0.70 and 1.8 < vm(11.0, 12.0) < 2.15 and -0.36 < vm(18.0, 19.0) < -0.27,
          "drives %.2f, %.2f, %.2f m/s" % (vm(8.0, 9.0), vm(11.0, 12.0), vm(18.0, 19.0)))

    # Alternating sample intervals bias a policy that reads every second tick.
    res = {}
    for mean2 in (True, False):
        r = rig((1.6, 0.8), expo=0.5)
        c, p = r.ctl, r.pad
        c.whl_mean2 = mean2
        s0 = c.sense

        def sense(now, c=c, s0=s0):
            s = s0(now)
            k = 0.8 if (c.n_tick - c.run_tick0) % c.policy_every == 0 else 1.2
            s["dwhl"] = [x * k for x in s["dwhl"]]
            return s
        c.sense = sense
        T.start_sequence(r)
        r.at(3.0, lambda: (p.hold(PAD["deadman"]), p.set_axis(PAD["vx_axis"], F)))
        r.at(8.0, lambda: p.set_axis(PAD["vx_axis"], 0.0))
        r.at(11.0, lambda: p.set_axis(PAD["vx_axis"], B))
        r.at(15.0, lambda: p.set_axis(PAD["vx_axis"], 0.0))
        S, K = go(r, 17.0)
        def w(a_, b_):
            return S[(S[:, 0] >= a_) & (S[:, 0] < b_), 1]

        res[mean2] = (
            c.state == control.RUN and not c.trips,
            float(w(3.0, 8.0).max()),
            float(w(6.0, 8.0).mean()),
            float(-w(13.0, 15.0).mean()),
        )
    print("wheel angle sampled unevenly with jitter, limit 1.6 / 0.8 m/s")
    check(res[True][0] and res[True][1] < 1.75 and abs(res[True][2] - 1.6) < 0.08 and res[True][3] < 0.95,
          "wheel speed over two ticks: peak %.2f, steady %.2f, backward %.2f m/s" % res[True][1:])
    check(res[False][0] and res[False][1] > 1.9 and res[False][3] > 1.0,
          "the last tick only: peak %.2f, steady %.2f, backward %.2f m/s - faster than commanded" % res[False][1:])

    print("2 m/s, delayed tick at 7 s (+4.2 ms), alternating sample offsets of 0.55 ms, 100 rad/s limit")
    a, b = late_tick(False, 100.0), late_tick(True, 100.0)
    check(
        a["late"] > 0.004 and b["late"] > 0.004 and a["dmax"] < 80.0 and b["dmax"] < 80.0,
        "the controller's wheel speed stays near the true 62 rad/s: at most %.0f (off) / %.0f (on) rad/s on the late "
        "tick"
        % (a["dmax"], b["dmax"]),
    )
    check(not a["why"] and not b["why"] and abs(b["v"] - 2.0) < 0.15,
          "RUN to the end, %.2f m/s, no trip (off: %s; on: %s)" % (b["v"], a["why"] or "none", b["why"] or "none"))

    print(
        "2 m/s (62 rad/s), wheel angles sampled +-0.55 ms in turn and one tick late 1.2 times a second; "
        "the speed limit put at 100 rad/s for this test"
    )
    off, on = late_angles(False, 100.0), late_angles(True, 100.0)
    check(
        off["why"].startswith("wheel speed") and off["w"] < 75.0 and off["tilt"] < 25.0,
        "without --late-wheel-angles: motors off (%s) with the wheels at %.0f rad/s and the robot upright (%.0f deg)"
        % (off["why"], off["w"], off["tilt"]),
    )
    check(
        not on["why"] and on["n"] >= 5 and abs(on["v"] - 2.0) < 0.15,
        "with it: RUN to the end, %.2f m/s, %d late angles (%s)" % (on["v"], on["n"], on["why"]),
    )
    off = late_angles(False, 1e9)
    check(
        off["cap"] > 1.9 and on["cap"] < 1.75,
        "the wheel torque's limit is asked for %.2f x the true speed at most, without it %.2f x"
        % (on["cap"], off["cap"]),
    )
    a, b = late_angles(False, 45.0, late=False), late_angles(True, 45.0, late=False)
    check(
        a["why"].startswith("wheel speed")
        and b["why"].startswith("wheel speed")
        and 0.5 < (b["t"] - a["t"]) * C.IO_HZ < 1.5,
        "a real overspeed (limit at 45 rad/s, no late angles) still switches off, %.0f ms later (at %.0f / %.0f rad/s)"
        % (1e3 * (b["t"] - a["t"]), a["w"], b["w"]),
    )

    r, o, said = drive("full stick 2.0 / 1.0 m/s with --stop-return", anchor=False)
    check(
        r.ctl.state == control.RUN
        and not r.ctl.trips
        and o["stop_f"] - o["rest_f"] > 0.1
        and not any("it stays here" in x for x in said),
        "it rolls back %.2f m after the stop (farthest %.2f m)" % (o["stop_f"] - o["rest_f"], o["stop_f"]),
    )

    r, o, said = drive("the default range with the same policy", fast=None)
    c = r.ctl
    check(
        c.state == control.RUN and not c.trips and abs(c.v_amax - spec.V_AMAX) < 1e-9 and c.vx_expo == 0.0,
        "RUN to the end, default follower, stick linear",
    )
    check(
        abs(o["v_f"] - C.VX_LIM) < 0.05 and abs(o["v_b"] + C.VX_LIM) < 0.05 and abs(o["stop_f"]) < 0.2,
        "%.2f / %.2f m/s, farthest %.2f m on" % (o["v_f"], o["v_b"], o["stop_f"]),
    )
    if FAILS:
        print("FAST FAILED: %s" % FAILS)
        sys.exit(1)
    print(
        "FAST OK: 2 m/s forward / 1 m/s backward with v12c (robot-like setup) on grip 0.9 and 0.4; "
        "the jump key cannot be taken past its limit (0.3 m/s; "
        "raised to 0.6 / 1.0 m/s it jumps and lands at that speed); default speed range retained"
    )


if __name__ == "__main__":
    main()
