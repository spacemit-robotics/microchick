"""Reference trajectory from the training env (microchick.simulation.env.ChickEnv, one robot, no noise, fixed
delays) for the
browser core parity test (web/tests/parity.mjs). python web/tests/make_ref.py <build> <out.json>"""
import json
import os
import sys

import mujoco
import numpy as np

from microchick.paths import ROOT

from microchick.policy import spec
from microchick.simulation.env import ChickEnv

SCHED = [(1.0, 0, 0, 0.1325), (1.5, 0.6, 0, 0.1325), (1.5, 0.2, 1.2, 0.15), (1.0, -0.3, 0, 0.12)]
OBS_DELAY, ACT_DELAY = 6, 3


def main():
    build, out = sys.argv[1], sys.argv[2]
    if mujoco.__version__ != "3.17.0":
        sys.exit("Web parity needs mujoco==3.17.0 to match the WASM package")
    env = ChickEnv(n_envs=1, n_threads=1, n_variants=1, randomize=False, push=False, build=build)
    env.realism = False
    env.max_t = 1e9
    k = int(np.argmin([abs(h - spec.HIP_STAND) for h, _ in env.table]))
    hip, st = env.table[k]
    env.state[0] = st
    env.hist[0] = st
    env.act[0] = 0.0
    env.act[0, 0:2] = (hip - spec.HIP_STAND) / spec.HIP_SCALE
    env.ctrl_prev[0] = [hip, hip, 0.0, 0.0]
    env.obs_delay[:] = OBS_DELAY
    env.act_delay[:] = ACT_DELAY
    pol = spec.NpPolicy(os.path.join(ROOT, "models/v5/policy.npz"))
    rows = []
    for secs, vx, wz, h in SCHED:
        for _ in range(int(round(secs / spec.DT))):
            env.cmd[:] = (vx, wz, h)
            env.t_cmd[:] = 1e9
            s = env.measure(env.delayed())
            o = spec.build_obs(s["g_b"], s["w_b"], s["hip"], s["dhip"], s["dwhl"], env.cmd, env.act)
            a = pol(o)
            _, _, done, info, _ = env.step(a)
            assert not done.any(), "reset in the reference run"
            q = env.state[0, env.i_qpos:env.i_qpos + env.nq]
            rows.append(dict(cmd=[vx, wz, h], obs=o[0].tolist(), act=np.clip(a[0], -1, 1).tolist(), qpos=q.tolist()))
    json.dump(dict(mujoco=mujoco.__version__, build=build, obs_delay=OBS_DELAY, act_delay=ACT_DELAY, rows=rows),
              open(out, "w"))
    env.close()
    print("ref", build, "mujoco", mujoco.__version__, len(rows), "policy steps ->", out)


if __name__ == "__main__":
    main()
