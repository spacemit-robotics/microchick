"""Check the simulated stand-up sequence across pitch, grip and slip conditions.
Exercise START rejection, recovery, abort, and emergency stop. The thresholds
below apply to the simulation, not to a physical enclosure."""
import math
import os
import sys

import mujoco
import numpy as np

from microchick.paths import ROOT

from microchick.control import config as C
from microchick.control import controller as control
from microchick.simulation import checks as T
from microchick.policy import spec

PAD = T.PAD
FAILS = []
FOLD, FOLD_STOP = 0.47, 0.6        # rad: folded hip angle and simulated joint stop
V_SLIDE = 0.05                     # m/s of rim over the floor from which a wheel has the sliding grip


def check(ok, what):
    print("  %-4s %s" % ("ok" if ok else "FAIL", what))
    if not ok:
        FAILS.append(what)


def pitch_deg(sim):
    R = sim.d.xmat[sim.base].reshape(3, 3)
    return math.degrees(math.atan2(R[0, 2], R[2, 2]))


def lay(r, mu, held):
    """Legs folded, then: held = pitch (deg) a hand props it at until the wheels start / None = let go, lying on
    its tail."""
    sim = r.sim
    m, d = sim.m, sim.d
    m.geom_friction[m.geom("floor").id, 0] = min(
        mu, 0.3
    )  # a contact takes the larger of its two: tail on floor 0.3 (hard plastic)
    m.geom_friction[m.geom("c_body").id, 0] = 0.3
    for g in ("c_wheel_l", "c_wheel_r"):
        m.geom_friction[m.geom(g).id, 0] = mu
    for n in ("hip_l", "hip_r"):
        m.jnt_range[m.joint(n).id][1] = FOLD_STOP
        m.dof_frictionloss[m.jnt_dofadr[m.joint(n).id]] = (
            0.12  # the drives' friction keeps the legs folded with the power off
        )
    t_keep = d.time
    if held is None:
        sim.release()
        d.qvel[4] = -1.0
    else:
        a = math.radians(held)
        sim.hand_quat = np.array([math.cos(a / 2), 0.0, math.sin(a / 2), 0.0])
    for k in range(int(3.0 / sim.dt)):
        for n in ("hip_l", "hip_r"):
            q, w = sim.joint(n)
            d.ctrl[sim.act[n]] = min(max(30.0 * (FOLD - q) - 0.8 * w, -3.0), 3.0) if k * sim.dt < 2.0 else 0.0
        if held is not None:
            d.xfrc_applied[:] = 0
            sim._hand_force()
        mujoco.mj_step(m, d)
    d.time = t_keep
    d.qvel[:] = 0
    d.ctrl[:] = 0
    mujoco.mj_forward(m, d)
    sim.v_prev = sim._site_vel()


def case(label, mu=0.9, muk=None, held=-30.0, lying=True, rise=True, estop=None, secs=5.0):
    print(label)
    pol = spec.NpPolicy(os.path.join(ROOT, "models/v9a/policy.npz"))
    r = T.Rig(pol, build="skeleton", d_cmd=0.007)
    r.ctl.rise_on, r.ctl.auto_trim, r.ctl.v_amax = rise, True, 1.0
    sim = r.sim
    m, d = sim.m, sim.d
    if lying:
        lay(r, mu, held)
    x0, p0 = float(d.qpos[0]), pitch_deg(sim)
    r.at(0.3, lambda: r.pad.press(PAD["start"]))
    if not lying:
        r.at(1.6, lambda: r.pad.press(PAD["start"]))
    if estop is not None:
        r.at(0.3 + estop, lambda: r.pad.press(PAD["estop"]))
    seen = dict(w=0.0, p_lo=p0, coast=False)
    wheels = [(m.geom("c_wheel_" + k).id, m.body("wheel_" + k).id, sim.jv["wheel_" + k]) for k in "lr"]
    step0 = mujoco.mj_step

    def step(mm, dd):
        step0(mm, dd)
        if dd is not d:
            return
        if muk is not None:
            R = dd.xmat[sim.base].reshape(3, 3)
            fwd = np.array([R[0, 0], R[1, 0], 0.0])
            fwd /= np.linalg.norm(fwd) + 1e-9
            va = np.zeros(6)
            for g, b, j in wheels:
                mujoco.mj_objectVelocity(mm, dd, mujoco.mjtObj.mjOBJ_BODY, b, va, 0)
                slide = abs(float(va[3:6] @ fwd) - C.WHEEL_R * (dd.qvel[j] + dd.qvel[4]))
                mm.geom_friction[g, 0] = muk if slide > V_SLIDE else mu
        seen["w"] = max(seen["w"], abs(dd.qvel[wheels[0][2]]), abs(dd.qvel[wheels[1][2]]))
        seen["p_lo"] = min(seen["p_lo"], pitch_deg(sim))

    def tick(c):
        r.on_tick(c)
        if lying and sim.hand and c.state == control.HOLD:
            sim.release()                       # the prop / the hand does not follow the robot
        seen["coast"] = seen["coast"] or (c.state == control.DAMP and c.damp_coast)

    mujoco.mj_step = step
    try:
        r.script.sort(key=lambda x: x[0])
        control.run_loop(r.ctl, sim.sleep_until, t_end=0.3 + secs, on_tick=tick)
    finally:
        mujoco.mj_step = step0
    S = np.array(r.samples)
    return r, S, [str(x) for x in r.out], float(d.qpos[0]) - x0, p0, seen


def stood(r, S, said, dx, t_max, dx_max):
    c = r.ctl
    check(
        c.state == control.RUN and not c.trips,
        "RUN at the end, no trip (%s %s)" % (c.state, [str(t)[:70] for t in c.trips]),
    )
    check(
        any("STAND-UP" in x for x in said) and any("takes over" in x for x in said),
        "the runtime stood it up and handed over",
    )
    check(
        r.t_run is not None and r.t_run - 0.3 < t_max,
        "RUN %.2f s after START (limit %.1f)" % ((r.t_run or 99) - 0.3, t_max),
    )
    check(abs(dx) < dx_max, "rolled %.2f m (limit %.1f)" % (dx, dx_max))
    check(
        abs(c.cmd[2] - spec.H_STAND) < 1e-6 and abs(r.sim.joint("hip_l")[0] - spec.HIP_STAND) < 0.05,
        "at the stand height (hip %+.2f)" % r.sim.joint("hip_l")[0],
    )
    check(
        abs(S[-200:, 1]).max() < 0.05 and S[-400:, 4].max() < 20.0,
        "stands still: %.3f m/s, tilt %.1f deg at most in the last seconds"
        % (abs(S[-200:, 1]).max(), S[-400:, 4].max()),
    )


def gave_up(r, said, dx, p0, seen, t_max, dx_max):
    c = r.ctl
    check(c.state == control.IDLE and not r.motors_on(), "motors off at the end (%s)" % c.state)
    check(len(c.trips) == 1 and c.trips[0][1].startswith("stand-up: ") and c.trips[0][0] - 0.3 <= t_max,
          "gave up %s (limit %.2f s)" % ([("%.2f s" % (t - 0.3), w[:60]) for t, w in c.trips], t_max))
    check(seen["coast"], "the wheels coast after it (no braking)")
    check(seen["w"] <= C.RISE_W_TRIP + 15.0, "wheels at %.0f rad/s at most (off at %.0f)" % (seen["w"], C.RISE_W_TRIP))
    check(abs(dx) < dx_max, "moved %.2f m (limit %.1f)" % (dx, dx_max))
    p = pitch_deg(r.sim)
    # falling back from the prop it rocks past its resting pitch (simulator: -69 deg) before it settles: the limit
    # is "did not go over"
    check(
        seen["p_lo"] > -80.0 and -55.0 < p < -35.0,
        "back on its tail: pitch %+.0f deg at the end, %+.0f at the lowest (from %+.0f)" % (p, seen["p_lo"], p0),
    )


def main():
    r, S, said, dx, p0, seen = case("propped at 60 deg to the floor, grip 0.9: stands up")
    check(abs(p0 + 30.0) < 3.0, "starts at pitch %+.1f deg" % p0)
    stood(r, S, said, dx, 1.6, 1.5)

    r, S, said, dx, p0, seen = case("propped at 60 deg, grip 0.8 / sliding 0.3: stands up", mu=0.8, muk=0.3)
    stood(r, S, said, dx, 2.0, 1.8)
    check(
        any("grip losses" in x and " 0 grip losses" not in x for x in said),
        "with grip losses on the way (%s)" % [x[10:80] for x in said if "grip losses" in x],
    )

    r, S, said, dx, p0, seen = case(
        "propped at 80 deg (leaning back 10), grip 0.4 / sliding 0.3: stands up", mu=0.4, muk=0.3, held=-10.0
    )
    check(
        abs(p0 + 10.0) < 3.0 and any("STAND-UP from pitch -1" in x for x in said),
        "starts the stand-up at pitch %+.1f deg, inside the usual start's tilt limit" % p0,
    )
    stood(r, S, said, dx, 1.6, 1.0)

    r, S, said, dx, p0, seen = case("propped at 60 deg, grip 0.5: gives up", mu=0.5, muk=0.5, secs=2.5)
    gave_up(r, said, dx, p0, seen, C.RISE_LIFT_S + 0.02, 0.5)

    r, S, said, dx, p0, seen = case(
        "lying on its tail, grip 0.8 / sliding 0.3 (the robot): gives up and stays",
        mu=0.8,
        muk=0.3,
        held=None,
        secs=2.5,
    )
    check(-50.0 < p0 < -38.0, "lies at pitch %+.1f deg" % p0)
    gave_up(r, said, dx, p0, seen, C.RISE_LIFT_S + 0.02, 0.5)

    r, S, said, dx, p0, seen = case("lying, option off: START refused", held=None, rise=False, secs=1.0)
    check(
        r.ctl.state == control.IDLE and not r.motors_on() and any("hold the robot upright" in x for x in said),
        "refused, motors off",
    )

    r, S, said, dx, p0, seen = case("held upright, option on: the usual start", lying=False, secs=4.0)
    c = r.ctl
    check(
        c.state == control.RUN and not c.trips and not any("STAND-UP" in x for x in said),
        "HOLD, START, RUN, no stand-up (%s)" % c.state,
    )

    r, S, said, dx, p0, seen = case("propped at 60 deg, e-stop 0.1 s after START", estop=0.1, secs=2.0)
    c = r.ctl
    check(
        c.state == control.IDLE and not r.motors_on() and len(c.trips) == 1 and c.trips[0][1] == "e-stop",
        "e-stop: motors off (%s)" % [w for _, w in c.trips],
    )
    check(seen["coast"], "the wheels coast after it")
    if FAILS:
        print("RISE FAILED: %s" % FAILS)
        sys.exit(1)
    print("RISE OK: simulated recovery, low-grip abort, emergency stop and normal start")


if __name__ == "__main__":
    main()
