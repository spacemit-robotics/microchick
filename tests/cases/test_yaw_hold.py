"""Test heading hold with a centred steering stick and a simulated yaw disturbance.

Check the sign, gain and rate limit. Steering, low speed and jumping
release the heading target. Straight driving reacquires it."""
import sys

import numpy as np


from microchick.control import config as C
from microchick.simulation import checks as T
from test_fast import F, FAILS, PAD, check, go, rig

K = 2.0                 # run.py --yaw-hold 2.0
TORQUE = 0.20           # Simulated yaw disturbance about the body z axis (N m).


def stick():
    """drive_command alone: the gated, clamped heading correction."""
    print(
        "the stick: straight above %.1f m/s holds the heading, a turn / a slow stick / a jump releases it"
        % C.YAW_HOLD_VMIN
    )
    r = rig(None, policy="v13p4")
    c, p = r.ctl, r.pad
    c.set_speed_range(4.0, 1.0, 0.7, 2.0, 0.0, 1.5, C.VX_TOP_FAST)
    c.yaw_hold = K
    c.s_last = {"w": [0.0, 0.0, 0.0]}
    p.hold(PAD["deadman"])

    def drive(vx, turn, ticks):
        p.set_axis(PAD["vx_axis"], vx)
        p.set_axis(PAD["wz_axis"], PAD["wz_sign"] * turn)
        c.cmd[1] = 0.0
        for _ in range(ticks):
            c.drive_command()
        return c.cmd[1], c.yaw_ref

    drive(F, 0.0, 10)                           # arms at heading 0
    c.heading = 0.1
    wz, ref = drive(F, 0.0, 200)                # 1 s
    check(ref is not None and abs(wz + K * 0.1) < 0.02, "straight at speed, 0.1 rad left: %+.2f rad/s of turn" % wz)
    c.heading = 1.0
    wz, _ = drive(F, 0.0, 400)
    check(abs(wz + C.YAW_HOLD_MAX) < 0.01, "1.0 rad left: the turn stops at YAW_HOLD_MAX (%+.2f rad/s)" % wz)
    c.heading = 1.0
    wz, ref = drive(F, 1.0, 200)
    check(
        ref is None and wz > 0.5,
        "the stick turned: no heading held (%+.2f rad/s, the sideways limit of the speed)" % wz,
    )
    c.heading = 1.0
    wz, ref = drive(0.3 * F, 0.0, 200)
    check(ref is None and abs(wz) < 0.01, "the speed command %.1f m/s: no heading held" % (0.3 * 4.0))
    c.heading = 1.0
    c.jkey_ph = 1  # a jump key pressed: the stick keeps its range but the heading is not held
    wz, ref = drive(F, 0.0, 200)
    check(ref is None, "a jump under way: no heading held")
    c.jkey_ph = 0
    drive(F, 0.0, 10)                           # arms at the heading now
    c.heading += 0.1
    wz, ref = drive(F, 0.0, 200)
    check(ref is not None and abs(wz + K * 0.1) < 0.02, "the jump over: held again (%+.2f rad/s)" % wz)


def sim(gain, torque, turn=False):
    r = rig(None, 0.9, "v13p4")
    c, p = r.ctl, r.pad
    c.late_ok = True
    c.v_amax = C.V_FOLLOW_FAST
    c.set_speed_range(4.0, 1.0, 0.7, 2.0, 0.0, 1.5, C.VX_TOP_FAST)
    c.yaw_hold = gain
    joint = r.sim.joint

    def sampled(name):  # Alternate the wheel-angle sampling offset each tick.
        q, w = joint(name)
        return (
            (q - w * (0.00055 if int(r.sim.clock() * C.IO_HZ) % 2 else -0.00055), w)
            if name.startswith("wheel")
            else (q, w)
        )

    r.sim.joint = sampled
    ext = np.zeros_like(r.sim.d.xfrc_applied)
    ext[r.sim.base, 5] = torque                 # a constant yaw torque to the left, as the drift measured
    T.start_sequence(r)
    r.at(3.0, lambda: (p.hold(PAD["deadman"]), p.set_axis(PAD["vx_axis"], F)))
    r.at(4.0, lambda: setattr(r.sim, "ext", ext))
    if turn:
        r.at(11.0, lambda: p.set_axis(PAD["wz_axis"], PAD["wz_sign"] * 1.0))
        r.at(12.5, lambda: p.set_axis(PAD["wz_axis"], 0.0))
    S, _ = go(r, 17.0 if turn else 13.0)
    return r, S


def psi(S, a, b):
    """The heading turned between a and b (rad, from the simulator's body yaw rate)."""
    k = (S[:, 0] >= a) & (S[:, 0] < b)
    return float(np.trapezoid(S[k, 2], S[k, 0]))


def main():
    stick()
    print("the robot model: a yaw torque of %.3f N m at speed, without and with --yaw-hold %.1f" % (TORQUE, K))
    r0, S0 = sim(0.0, TORQUE)
    r1, S1 = sim(K, TORQUE, turn=True)
    t = S0[:, 0]
    v = S0[(t >= 10.0) & (t < 11.0), 1].mean()
    d0, d1 = psi(S0, 4.5, 11.0), psi(S1, 4.5, 11.0)
    print(
        "    without: %.1f m/s, %.3f rad; with: %.1f m/s, %.3f rad"
        % (v, d0, S1[(S1[:, 0] >= 10.0) & (S1[:, 0] < 11.0), 1].mean(), d1)
    )
    check(abs(d0) > 0.15, "the torque alone turns it (%.2f rad over 6.5 s)" % d0)
    check(
        abs(d1) < 0.4 * abs(d0),
        "with the hold the heading stays: %.3f rad (%.0f %% of %.3f)" % (d1, 100 * abs(d1) / abs(d0), d0),
    )
    check(S1[:, 4].max() < 20.0, "and it stays up: the largest tilt %.0f deg" % S1[:, 4].max())
    check(
        S1[(S1[:, 0] >= 10.0) & (S1[:, 0] < 11.0), 1].mean() > 3.0,
        "at %.1f m/s" % S1[(S1[:, 0] >= 10.0) & (S1[:, 0] < 11.0), 1].mean(),
    )
    t = S1[:, 0]
    turn = psi(S1, 11.0, 12.5)
    after = psi(S1, 13.5, 16.5)
    print(
        "    the stick turned 11.0-12.5 s at %.1f m/s: %.2f rad; straight again 13.5-16.5 s: %.3f rad"
        % (S1[(t >= 11.2) & (t < 12.4), 1].mean(), turn, after)
    )
    check(abs(turn) > 0.4, "a turned stick still turns it (%.2f rad)" % turn)
    check(abs(after) < 0.06, "straight again, the new heading is held (%.3f rad over 3 s)" % after)
    print("FAILED: %d" % len(FAILS) if FAILS else "YAW HOLD OK")
    return 1 if FAILS else 0


if __name__ == "__main__":
    sys.exit(main())
