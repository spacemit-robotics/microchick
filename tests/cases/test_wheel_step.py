"""tools/hardware/wheel_step.py against the simulated hardware: the step analysis has to return what the model holds
(wheel inertia, bus delays, torque as commanded) and the ramp the break-away torque of the floor friction set; the
hip step has to read the kd set from an ideal drive and to show a lagging drive as ringing."""
import sys

import numpy as np


from microchick.control import config as C
from microchick.drivers import dm_motor as dm
from microchick.simulation import checks as T
from tools.hardware import wheel_step as W
import mujoco
from microchick.simulation.backend import Sim

FAILS = []


def check(ok, what):
    print("  %-4s %s" % ("ok" if ok else "FAIL", what))
    if not ok:
        FAILS.append(what)


def rig(friction):
    sim = Sim(build="skeleton", truth=T.TRUTH)
    sim.m.geom_friction[:, 0] = friction
    bus = dm.MotorBus(sim.bus, [dm.Motor(n, s, m) for n, s, m in C.MOTORS], clock=sim.clock)
    def sleep(dt):
        return sim.advance_to(sim.clock() + dt)
    bus.read_limits(sleep=sleep)
    sleep(1.0)  # hips are off: the robot sinks into its crouch, the hand keeps it upright
    return sim, bus, sleep


def lifted(lag=None):
    """Body fixed in the air, legs free: the hip step set-up."""
    sim = Sim(build="skeleton", truth=T.TRUTH, lag=lag)
    pose = sim.d.qpos[0:7].copy()
    pose[2] += 0.12

    def held():                                  # pinned: the pose is put back before every physics step
        sim.d.qpos[0:7] = pose
        sim.d.qvel[0:6] = 0.0
    sim._hand_force = held
    bus = dm.MotorBus(sim.bus, [dm.Motor(n, s, m) for n, s, m in C.MOTORS], clock=sim.clock)
    def sleep(dt):
        return sim.advance_to(sim.clock() + dt)
    bus.read_limits(sleep=sleep)
    sleep(1.0)                                   # legs hang
    return sim, bus, sleep


def hip_case(c, lag):
    from microchick.policy import spec
    sim, bus, sleep = lifted(lag)
    M = {m.name: m for m in bus.motors}
    res = {}
    for name in ("hip_l", "hip_r"):
        m, sign, off = M[name], float(c["motors"][name]["sign"]), float(c["motors"][name]["offset"])
        for _ in range(3):
            bus.refresh(m)
            sleep(0.02)
            bus.poll()
        bus.enable(m)
        R = W.hip_run(bus, m, sign, off, spec.HIP_STAND, 0.05, spec.HIP_KP, spec.HIP_KV, clock=sim.clock, sleep=sleep)
        bus.disable(m)
        sleep(0.3)
        a = W.analyse_hip(R, spec.HIP_KP, spec.HIP_KV)
        Mf = np.zeros((sim.m.nv, sim.m.nv))
        if hasattr(sim.d, "qM"):
            mujoco.mj_fullM(sim.m, Mf, sim.d.qM)
        else:
            mujoco.mj_fullM(sim.m, sim.d, Mf)
        a["j_model"] = float(Mf[sim.jv[name], sim.jv[name]])
        a["n"] = len(a["jumps"])
        res[name] = a
    res["off"] = not [mm.name for mm in sim.bus.motors.values() if mm.enabled]
    res["lag"] = (sim.bus.d_cmd + sim.bus.d_fb) * 1e3
    return res


def main():
    c = T.calib_from(T.TRUTH)
    from microchick.policy import spec
    ideal = hip_case(c, None)
    for name in ("hip_l", "hip_r"):
        a = ideal[name]
        # kd 0.8 on the free leg (model inertia j_model) is ~1.5x critical: the slow pole kp / kd carries the response
        check(
            a["n"] == 12
            and abs(a["kd_eff"] / spec.HIP_KV - 1) < 0.25
            and a["overshoot"] < 0.05
            and abs(a["amp"] - 1) < 0.1
            and ideal["lag"] - 1.5 < a["dead_ms"] < ideal["lag"] + 2 * W.PERIOD * 1e3 + 1.5
            and a["zeta"] > 1.0,
            "%s step, ideal drive: %d jumps, damping %.2f (set %.2f), damping ratio %.1f (model leg %.2e kg m2), "
            "settles at %.2f, dead time %.1f ms (bus %.0f), overshoot %.0f %%, torque %.2f x law %.1f ms late"
            % (
                name,
                a["n"],
                a["kd_eff"],
                spec.HIP_KV,
                a["zeta"],
                a["j_model"],
                a["amp"],
                a["dead_ms"],
                ideal["lag"],
                100 * a["overshoot"],
                a["tau_gain"],
                a["tau_lag_ms"],
            ),
        )
    check(ideal["off"], "all motors off after the hip runs")
    lagged = hip_case(c, dict(hip_tau=0.005, hip_vel=0.006))
    for name in ("hip_l", "hip_r"):
        a, b = lagged[name], ideal[name]
        check(
            a["zeta"] < 0.5 and a["overshoot"] > 0.2 and a["tau_lag_ms"] > b["tau_lag_ms"] + 2.0,
            "%s step, drive with 5 ms torque lag + 6 ms speed filter: damping ratio %.2f (ideal %.2f), "
            "damping as applied "
            "%.2f, overshoot %.0f %%, rings at %.0f Hz, torque %.2f x law %.1f ms late (ideal %.1f)"
            % (
                name,
                a["zeta"],
                b["zeta"],
                a["kd_eff"],
                100 * a["overshoot"],
                a["ring_hz"],
                a["tau_gain"],
                a["tau_lag_ms"],
                b["tau_lag_ms"],
            ),
        )
    # air: no grip at all = a free wheel
    sim, bus, sleep = rig(1e-4)
    M = {m.name: m for m in bus.motors}
    for name in ("wheel_l", "wheel_r"):
        m, sign = M[name], float(c["motors"][name]["sign"])
        for d in (1.0, -1.0):
            bus.enable(m)
            R = W.step_run(bus, m, sign, d * 0.03, clock=sim.clock, sleep=sleep)
            bus.disable(m)
            sleep(0.05)
            a = W.analyse_step(R)
            lag = (sim.bus.d_cmd + sim.bus.d_fb) * 1e3
            dof = sim.jv[name]
            c0, b0 = float(sim.m.dof_frictionloss[dof]), float(sim.m.dof_damping[dof])
            acc = (0.03 - c0) / W.J_MODEL / 0.03            # the model wheel has dry + speed-proportional friction
            tc = W.J_MODEL / b0 * 1e3
            check(
                abs(a["acc_per_nm"] / acc - 1) < 0.1
                and abs(a["t_const_ms"] / tc - 1) < 0.25
                and lag - 1 < a["dead_ms"] < lag + 2 * W.PERIOD * 1e3 + 1
                and abs(a["tau_ratio"] - 1) < 0.05
                and abs(R[-1, 5]) < 1.0,
                "%s %+.0f air: first acceleration %.0f per N m (model %.0f), time constant %.0f ms (model %.0f), dead "
                "time %.1f ms (bus %.0f), torque ratio %.2f, rise %.1f ms, stopped at %.1f rad/s"
                % (
                    name,
                    d,
                    a["acc_per_nm"],
                    acc,
                    a["t_const_ms"],
                    tc,
                    a["dead_ms"],
                    lag,
                    a["tau_ratio"],
                    a["rise_ms"],
                    R[-1, 5],
                ),
            )
    check(not [mm.name for mm in sim.bus.motors.values() if mm.enabled], "all motors off after the air runs")
    # grip: break-away torque = mu * N * r with half the weight on each wheel
    for mu in (0.2, 0.5):
        sim, bus, sleep = rig(mu)
        M = {m.name: m for m in bus.motors}
        mass = float(sim.m.body_mass.sum())
        for name in ("wheel_l", "wheel_r"):
            m, sign = M[name], float(c["motors"][name]["sign"])
            bus.enable(m)
            R = W.ramp_run(bus, m, sign, 1.0, 0.3, clock=sim.clock, sleep=sleep)
            bus.disable(m)
            sleep(0.05)
            a = W.analyse_ramp(R, mass)
            check(
                a["broke"] and abs(a["mu"] / mu - 1) < 0.25,
                "%s grip at friction %.2f: breaks away at %.3f N m -> %.2f"
                % (name, mu, a["tau"], a.get("mu", float("nan"))),
            )
    print("FAILED: %d" % len(FAILS) if FAILS else "WHEEL STEP OK")
    sys.exit(1 if FAILS else 0)


if __name__ == "__main__":
    main()
