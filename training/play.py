"""Evaluate a trained policy (numpy MLP from policy.npz) in the training env with fixed commands.
python training/play.py runs/example/policy.npz [--cmds "0,0,0.1325;0.5,0,0.1325"] [--secs 8]"""
import argparse

import numpy as np

from microchick.simulation import env as CE
from microchick.simulation.env import ChickEnv
from microchick.policy.spec import NpPolicy


def hold(env, cmd):
    env.cmd[:] = cmd
    env.cmd_t[:] = cmd
    env.t_cmd[:] = 1e9


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("policy")
    ap.add_argument("--cmds", default="0,0,0.1325;0.4,0,0.1325;-0.4,0,0.1325;0,1.5,0.1325;0,0,0.115;0,0,0.17")
    ap.add_argument("--secs", type=float, default=8.0)
    ap.add_argument("--envs", type=int, default=32)
    ap.add_argument("--push", action="store_true")
    a = ap.parse_args()
    pol = NpPolicy(a.policy)
    dt = CE.DT  # one env step = one policy step: 0.01 s, 0.005 s in the 200 Hz profiles
    assert abs(pol.hz * dt - 1.0) < 1e-9, (
        "policy for %d Hz, env steps of %g s: set CHICK_PROFILE (v10 / v11 = 200 Hz)" % (pol.hz, dt)
    )
    every = int(round(0.5 / dt))
    for c in a.cmds.split(";"):
        cmd = np.array([float(v) for v in c.split(",")])
        env = ChickEnv(n_envs=a.envs, n_threads=8, seed=5, randomize=True, push=a.push)
        env.max_t = 1e9
        hold(env, cmd)
        assert pol.obs_dim == env.obs_dim, (
            "policy takes %d inputs, the env gives %d: set CHICK_PROFILE (v7 = with position error)"
            % (pol.obs_dim, env.obs_dim)
        )
        o = env.obs()
        falls, rows, steps = 0, [], []
        for k in range(int(round(a.secs / dt))):
            o, r, d, info, _ = env.step(pol(o))
            hold(env, cmd)
            falls += int(info["fell"].sum())
            steps.append(info["a_step"].mean())
            if k % every == every - 1:
                s = env.measure(env.state)
                pitch = np.degrees(np.arcsin(np.clip(s["g_b"][:, 0], -1, 1)))
                rows.append((k + 1) * dt)
                print(
                    "  t %4.1f  v %+.2f (sd %.2f)  wz %+.2f  z %.4f  pitch %+5.1f deg  hip %+.2f %+.2f  whl %+6.1f "
                    "rad/s  a %s"
                    % (
                        (k + 1) * dt,
                        s["v_fwd"].mean(),
                        s["v_fwd"].std(),
                        s["wz"].mean(),
                        s["z"].mean(),
                        pitch.mean(),
                        s["hip"][:, 0].mean(),
                        s["hip"][:, 1].mean(),
                        s["dwhl"].mean(),
                        np.round(env.act.mean(0), 2),
                    )
                )
        print(
            "cmd vx %+.2f wz %+.2f h %.4f  -> falls %d in %d env x %.0f s | position error at the end: x %.3f m, "
            "yaw %.3f rad (mean |.|) | action change per step %.4f (mean |.|, last half)"
            % (
                *cmd,
                falls,
                a.envs,
                a.secs,
                np.abs(env.pos_err[:, 0]).mean(),
                np.abs(env.pos_err[:, 1]).mean(),
                np.mean(steps[len(steps) // 2 :]),
            )
        )
        env.close()


if __name__ == "__main__":
    main()
