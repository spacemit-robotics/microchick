"""Up to 4 m/s with models/v13p4 (run.py --vx-lim 4:1 --late-wheel-angles) and the brake ramp of its own
(--vx-brake), on
test_fast.py's robot-like model:
  the ramp: away from standstill --vx-acc, towards it --vx-brake, a reversal brakes to 0 and then speeds up; without the
  option one ramp both ways;
  the limit: 4 m/s only when asked for (control.set_speed_range's top; run.py's rules: test_run_fast.py);
  the drive: full stick, let go, turn at speed, full forward -> full backward, with the wheel angles subject to
  alternating timing jitter, on grip 0.9 and 0.5.
The numbers checked are the simulator's own + about 30 % ."""
import sys

import numpy as np


from microchick.control import config as C
from microchick.control import controller as control
from microchick.simulation import checks as T
from test_fast import B, F, FAILS, PAD, check, go, rig

DT = 1.0 / C.IO_HZ


def ramp(brake, stick):
    """The speed command per tick for stick = [(ticks, axis)], 4 / 1 m/s, ramp 0.7: drive_command alone, no robot."""
    r = rig(None, policy="v13p4")
    c, p = r.ctl, r.pad
    c.set_speed_range(4.0, 1.0, 0.7, 0.0, 0.0, brake, C.VX_TOP_FAST)
    out = []
    p.hold(PAD["deadman"])
    for n, x in stick:
        p.set_axis(PAD["vx_axis"], x)
        for _ in range(n):
            c.drive_command()
            out.append(c.cmd[0])
    return np.array(out), c


def refused(**kw):
    c = rig(None, policy="v13p4").ctl
    a = dict(fwd=2.0, back=1.0, acc=0.7, a_lat=2.0)
    a.update(kw)
    try:
        c.set_speed_range(**a)
    except AssertionError as ex:
        return str(ex), c
    return "", c


def drive(mu):
    r = rig(None, mu, "v13p4")
    c, p = r.ctl, r.pad
    c.late_ok = True
    c.v_amax = C.V_FOLLOW_FAST                       # run.py's default for this network
    c.set_speed_range(4.0, 1.0, 0.7, 2.0, 0.0, 1.5, C.VX_TOP_FAST)
    joint = r.sim.joint

    def sampled(name):                               # +-0.55 ms in turn, as test_fast.late_angles
        q, w = joint(name)
        return (
            (q - w * (0.00055 if int(r.sim.clock() * C.IO_HZ) % 2 else -0.00055), w)
            if name.startswith("wheel")
            else (q, w)
        )

    r.sim.joint = sampled
    T.start_sequence(r)
    r.at(3.0, lambda: (p.hold(PAD["deadman"]), p.set_axis(PAD["vx_axis"], F)))
    r.at(11.0, lambda: p.set_axis(PAD["vx_axis"], 0.0))
    r.at(16.0, lambda: (p.set_axis(PAD["vx_axis"], F), p.set_axis(PAD["wz_axis"], PAD["wz_sign"] * 1.0)))
    r.at(24.0, lambda: p.set_axis(PAD["wz_axis"], 0.0))
    r.at(25.0, lambda: p.set_axis(PAD["vx_axis"], B))
    r.at(30.0, lambda: p.set_axis(PAD["vx_axis"], 0.0))
    S, K = go(r, 34.0)
    t = S[:, 0]
    x = np.cumsum(S[:, 1]) * np.median(np.diff(t))
    def w(a, b, col=1):
        return S[(t >= a) & (t < b), col]
    def far(a, b):
        return float(x[(t >= a) & (t < b)].max() - x[np.searchsorted(t, a)])

    return r, dict(
        v=w(10.0, 11.0).mean(),
        stop=far(11.0, 16.0),
        rest=abs(w(15.0, 16.0)).max(),
        v_turn=w(23.0, 24.0).mean(),
        wz=abs(w(23.0, 24.0, 2).mean()),
        rev=far(25.0, 30.0),
        v_b=w(29.0, 30.0).mean(),
        end=abs(w(33.0, 34.0)).max(),
        tilt=S[t > 1.7, 4].max(),
    )


def main():
    print("the speed command's ramp, 4.0 / 1.0 m/s, 0.7 m/s2, brake 2.0: full, half, let go, full, full back, let go")
    st = [(1300, F), (400, 0.5 * F), (300, 0.0), (1300, F), (900, B), (200, 0.0)]
    v, c = ramp(2.0, st)
    d = np.diff(np.concatenate([[0.0], v])) / DT
    e = np.cumsum([n for n, _ in st])
    def at(k):
        return float(v[k - 1])

    check(
        abs(at(e[0]) - 4.0) < 1e-9
        and abs(at(e[1]) - 2.0) < 1e-9
        and at(e[2]) == 0.0
        and abs(at(e[4]) + 1.0) < 1e-9
        and at(e[5]) == 0.0,
        "it gets where the stick points: %s" % [round(at(k), 3) for k in e],
    )
    was = np.concatenate([[0.0], v[:-1]])
    same = v * was >= 0.0  # not the one tick that crosses 0 (up to 0.01 m/s past it with the brake ramp)
    up, down = d[same & (np.abs(v) > np.abs(was))], d[same & (np.abs(v) < np.abs(was))]
    check(
        abs(np.abs(up).max() - 0.7) < 1e-6 and abs(np.median(np.abs(up)) - 0.7) < 1e-6,
        "away from standstill %.2f m/s2" % np.abs(up).max(),
    )
    check(
        abs(np.abs(down).max() - 2.0) < 1e-6 and abs(np.median(np.abs(down)) - 2.0) < 1e-6,
        "towards it %.2f m/s2" % np.abs(down).max(),
    )
    r0 = e[3]
    n0 = int(np.argmax(v[r0:] <= 0.0))
    check(
        abs(n0 * DT - 2.0) < 0.02 and abs((int(np.argmax(v[r0:] <= -1.0 + 1e-9)) - n0) * DT - 1.0 / 0.7) < 0.03,
        "full forward -> full backward: at 0 after %.2f s (4 / 2.0), at -1 m/s %.2f s later (1 / 0.7)"
        % (n0 * DT, (int(np.argmax(v[r0:] <= -1.0 + 1e-9)) - n0) * DT),
    )
    check(c.v_amax == 4.0, "the follower goes by the steeper ramp: %.1f m/s2" % c.v_amax)
    v1, c1 = ramp(None, st)
    want, g = [], 0.0
    for n, x in st:                                  # symmetric ramp without --vx-brake
        goal = x * PAD["vx_sign"] * (4.0 if x * PAD["vx_sign"] > 0 else 1.0)
        for _ in range(n):
            g += min(max(goal - g, -0.7 * DT), 0.7 * DT)
            want.append(g)
    check(
        np.array_equal(v1, np.array(want)) and c1.v_amax == 1.4,
        "without --vx-brake: one ramp both ways, to the last bit (follower %.1f)" % c1.v_amax,
    )

    print("limits")
    for kw, say in (
        (dict(fwd=2.1), "2.0 m/s"),
        (dict(fwd=4.1, top=C.VX_TOP_FAST), "4.0 m/s"),
        (dict(brake=0.4), "brake ramp"),
        (dict(brake=3.1), "brake ramp"),
        (dict(brake=0.0), "brake ramp"),
    ):
        why, c = refused(**kw)
        check(say in why and c.vx_lim == C.VX_LIM and c.vx_brake is None, "%s refused: %s" % (kw, why))
    why, c = refused(fwd=4.0, top=C.VX_TOP_FAST, brake=1.0)
    check(not why and (c.vx_lim, c.vx_brake) == (4.0, 1.0), "4.0 with the higher top taken")

    for mu in (0.9, 0.5):
        print("full stick 4.0 / 1.0 m/s, ramp 0.7, brake 1.5, grip %.1f, wheel angles sampled unevenly" % mu)
        r, o = drive(mu)
        c = r.ctl
        print("        " + ", ".join("%s %.2f" % kv for kv in o.items()))
        check(
            c.state == control.RUN and not c.trips,
            "RUN to the end, no trip (%s %s)" % (c.state, [w[:40] for _, w in c.trips]),
        )
        check(o["v"] > 3.3, "forward %.2f m/s" % o["v"])
        check(
            0.0 < o["stop"] < 7.5 and o["rest"] < 0.3,
            "stick let go: farthest %.2f m on, still %.2f m/s after 4 s" % (o["stop"], o["rest"]),
        )
        check(
            o["v_turn"] > 3.0 and 0.3 < o["wz"] < 0.7,
            "a turn at %.2f m/s: %.2f rad/s (2 m/s2 sideways)" % (o["v_turn"], o["wz"]),
        )
        check(
            o["rev"] < 7.5 and -1.3 < o["v_b"] < -0.8,
            "full forward -> full backward: farthest %.2f m on, then %.2f m/s" % (o["rev"], o["v_b"]),
        )
        check(
            o["tilt"] < 36.0 and o["end"] < 0.3,
            "tilt %.0f deg at most (trip at %.0f), slow at the end (%.2f m/s)" % (o["tilt"], C.TILT_TRIP_DEG, o["end"]),
        )
    if FAILS:
        print("FAST4 FAILED: %s" % FAILS)
        sys.exit(1)
    print(
        "FAST4 OK: v13p4 at full stick 4 / 1 m/s with a gentle start and a short stop on grip 0.9 and 0.5; "
        "the ramps; the limits"
    )


if __name__ == "__main__":
    main()
