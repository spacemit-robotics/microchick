"""Push recovery: RL policy vs the LQR of hardware/cad/sim.py on the nominal model.
Robot stands still; at t = 1 s the base gets a velocity kick dv (forward / backward); survive 3 s more?
The LQR reads the exact MuJoCo state (no noise, 1 kHz); the policy sees noisy IMU / encoders at the policy rate.
python -m training.push_test runs/example/policy.npz"""
import os
import sys

import mujoco
import numpy as np

from microchick.paths import ROOT


from microchick.simulation.env import ChickEnv, DT
from microchick.policy.spec import NpPolicy

KIND = sys.argv[2] if len(sys.argv) > 2 else "lin"           # lin: base speed kick (m/s); ang: pitch-rate kick (rad/s)
DVS = np.round(np.arange(0.5, 4.01, 0.25), 2) if KIND == "lin" else np.round(np.arange(1.0, 12.01, 1.0), 2)
IDX = 0 if KIND == "lin" else 4                              # qvel index: x speed / body-frame pitch rate


def rl_test(path):
    pol = NpPolicy(path)
    if abs(pol.hz * DT - 1.0) > 1e-9:
        raise ValueError("Policy frequency differs from CHICK_PROFILE")
    kicks = np.r_[DVS, -DVS]
    n = len(kicks)
    env = ChickEnv(n_envs=n, n_threads=4, seed=7, randomize=False, push=False)
    env.max_t = 1e9
    k = int(np.argmin([abs(h - env.hip_stand) for h, _ in env.table]))
    env.place(np.arange(n), env.table[k][1], env.table[k][0])
    fell, vmax = np.zeros(n, bool), np.zeros(n)
    for step in range(round(4.0 / DT)):
        env.cmd[:], env.t_cmd[:] = [0.0, 0.0, 0.1325], 1e9
        env.cmd_t[:] = env.cmd
        if step == round(1.0 / DT):
            env.state[:, env.i_qvel + IDX] += kicks
        o, r, d, info, _ = env.step(pol(env.obs()))
        fell |= info["fell"]
        vmax = np.maximum(vmax, np.abs(env.measure(env.state)["v_fwd"]))
    env.close()
    return kicks, fell


def lqr_test():
    from microchick import geometry as P
    os.chdir(ROOT)
    from hardware.cad import sim
    res = []
    for dv in np.r_[DVS, -DVS]:
        rob = sim.Robot()
        m, d = rob.m, rob.d
        rob.place_balanced(P.Z_STAND)
        ctl = sim.Controller(rob)
        ctl.gains_for(P.Z_STAND)
        dt, t, step, fell = m.opt.timestep, 0.0, 0, False
        ctl.step(dt, 0.0)
        while t < 4.0:
            if step == int(round(1.0 / dt)):
                d.qvel[IDX] += dv
            if step % 2 == 0:
                ctl.step(dt * 2, t)
            mujoco.mj_step(m, d)
            t += dt
            step += 1
            Rb = d.xmat[rob.base].reshape(3, 3)
            if Rb[2, 2] < 0.6 or rob.contacts()[1] or not np.isfinite(d.qpos).all():
                fell = True
                break
        res.append(fell)
    return np.r_[DVS, -DVS], np.array(res)


def summary(name, kicks, fell):
    fwd = [k for k, f in zip(kicks, fell) if k > 0 and not f]
    bwd = [-k for k, f in zip(kicks, fell) if k < 0 and not f]
    def first_fail(sgn):
        return min([abs(k) for k, f in zip(kicks, fell) if f and k * sgn > 0], default=None)
    print("%-6s survives up to: + %s (first fall %s), - %s (first fall %s)" % (
        name, max(fwd, default=0), first_fail(1), max(bwd, default=0), first_fail(-1)))
    print("       " + " ".join("%+.1f:%s" % (k, "X" if f else ".") for k, f in zip(kicks, fell)))


if __name__ == "__main__":
    print("kick:", "base speed, m/s" if KIND == "lin" else "pitch rate, rad/s")
    summary("RL", *rl_test(sys.argv[1]))
    summary("LQR", *lqr_test())
