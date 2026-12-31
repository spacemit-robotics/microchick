"""Hand-over on floors with little grip, through the real controller (src/microchick/control/controller.py) and the
simulated hardware.
Each case: HOLD with the hand at `off` degrees from the model's balance pitch -> RUN -> hand lets go after 50 ms ->
6 s. "stands" = no trip, rolled less than 0.30 m and wheels below 60 rad/s (the speed command is zero); "runs away" =
stayed up but broke one of the two. Columns: outcome, largest tilt, largest wheel speed (no-load speed = 178
rad/s), how far it rolled, rms of the
action change per policy step (hips / wheels) = shaking.
`gyro x k` scales body rates in the observation to probe sensitivity to model error.
  usage: python tools/analysis/grip_test.py [--policy models/v5/policy.npz] [--build skeleton|full] [--quick]"""
import argparse
import math
import os

import numpy as np

from microchick.paths import ROOT


import mujoco
from microchick.control import controller as control
from microchick.simulation import checks as T
from microchick.policy import spec

CI = control.COLUMNS.index
ROLL_MAX, WHEEL_MAX = 0.30, 60.0      # m, rad/s: limits for "stands" (chosen; a clean stand rolls 1-2 cm at < 20 rad/s)


class Seen:
    """Policy behind a sensor that reads the body rates k times too large."""
    def __init__(self, pol, gyro):
        self.pol, self.obs_dim, self.k = pol, pol.obs_dim, np.ones(pol.obs_dim)
        self.k[3:6] = gyro

    def __call__(self, o):
        return self.pol(np.asarray(o) * self.k)


def case(pol, build, friction, off, gyro=1.0, secs=6.0):
    r = T.Rig(Seen(pol, gyro) if gyro != 1.0 else pol, build=build)
    s = r.sim
    s.m.geom_friction[:, 0] = friction
    d = math.radians(off)
    q = np.zeros(4)
    mujoco.mju_mulQuat(q, s.hand_quat, np.array([math.cos(d / 2), 0.0, math.sin(d / 2), 0.0]))
    s.hand_quat = q
    x0 = [None]
    T.start_sequence(r)
    r.at(1.6, lambda: x0.__setitem__(0, s.d.qpos[0:2].copy()))
    r.run(1.6 + secs)
    L = r.log.array()
    run = L[L[:, 1] == control.CODE[control.RUN]]
    trips = [w for _, w in r.ctl.trips]
    A = run[:, CI("a0"):CI("a0") + 4][::2]
    dA = np.diff(A, axis=0).std(0) if len(A) > 3 else np.zeros(4)
    whl = max(np.abs(run[:, CI("dwhl_l")]).max(), np.abs(run[:, CI("dwhl_r")]).max()) if len(run) else 0.0
    dist = float(np.linalg.norm(s.d.qpos[0:2] - x0[0])) if x0[0] is not None else float("nan")
    up = not trips and len(run) * 0.005 > secs - 0.3
    ok = up and dist < ROLL_MAX and whl < WHEEL_MAX  # the command is zero speed: staying up while racing away fails
    return dict(
        ok=ok,
        up=up,
        t=len(run) * 0.005,
        trip=trips[0] if trips else "",
        tilt=r.max_tilt_run,
        whl=whl,
        dist=dist,
        hip=float(dA[:2].mean()),
        wheel=float(dA[2:].mean()),
    )


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--policy", default=os.path.join(ROOT, "models/v5/policy.npz"))
    ap.add_argument("--build", default="skeleton", choices=("skeleton", "full"))
    ap.add_argument("--quick", action="store_true")
    a = ap.parse_args()
    pol = spec.NpPolicy(a.policy)
    print("policy %s, build %s" % (a.policy, a.build))
    fr = (0.9, 0.2) if a.quick else (0.9, 0.5, 0.3, 0.2, 0.15, 0.1)
    offs = (0.0, 6.0) if a.quick else (-6.0, 0.0, 4.0, 6.0)
    cases = [(f, o, 1.0) for f in fr for o in offs]
    cases += [(f, o, g) for g in (2.0, 3.0) for f in ((0.9,) if a.quick else (0.9, 0.3, 0.15)) for o in (0.0, 4.0)]
    n_ok = 0
    print("friction  off  gyro x | result          tilt  wheel max  rolled  step hips  step wheels")
    for f, o, g in cases:
        c = case(pol, a.build, f, o, g)
        n_ok += c["ok"]
        print(
            "  %4.2f   %+3.0f   %3.1f   | %-14s %5.1f   %6.0f   %5.2f m   %.3f      %.3f"
            % (
                f,
                o,
                g,
                "stands" if c["ok"] else "runs away" if c["up"] else ("%s @%.1fs" % (c["trip"][:9], c["t"])),
                c["tilt"],
                c["whl"],
                c["dist"],
                c["hip"],
                c["wheel"],
            )
        )
    print("stands in %d of %d cases" % (n_ok, len(cases)))


if __name__ == "__main__":
    main()
