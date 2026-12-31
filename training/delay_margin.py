"""Fall counts with obs / action delays pinned (ms), beyond the training range. python training/delay_margin.py
runs/example/policy.npz"""

import sys

from microchick.simulation.env import ChickEnv, DT
from microchick.policy.spec import NpPolicy
pol = NpPolicy(sys.argv[1])
if abs(pol.hz * DT - 1.0) > 1e-9:
    raise ValueError("Policy frequency differs from CHICK_PROFILE")
print("falls in 32 envs x 10 s (cmd vx 0.4 / 0, pushes), obs delay rows x action delay cols (ms)")
print("obs\\act " + "".join("%6d" % a for a in (0, 3, 6, 10)))
for od in (0, 8, 14, 17, 19):
    row = []
    for ad in (0, 3, 6, 10):
        f = 0
        for vx in (0.4, 0.0):
            env = ChickEnv(n_envs=32, n_threads=4, seed=21, randomize=True, push=True)
            env.max_t = 1e9
            env.obs_delay[:] = od
            env.act_delay[:] = ad
            for k in range(round(10.0 / DT)):
                env.cmd[:], env.t_cmd[:] = [vx, 0, 0.1325], 1e9
                env.cmd_t[:] = env.cmd
                _, _, _, info, _ = env.step(pol(env.obs()))
                f += int(info["fell"].sum())
                env.obs_delay[:] = od
                env.act_delay[:] = ad  # resets draw new delays; pin them
            env.close()
        row.append(f)
    print("%7d " % od + "".join("%6d" % x for x in row), flush=True)
