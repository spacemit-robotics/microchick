"""The LQR as a teacher in the policy's own terms: a fixed function of the policy's 21 inputs (spec.build_obs with the
position error), run at the policy rate (100 Hz). What the robot's LQR (src/microchick/policy/lqr.py, 200 Hz) keeps
as internal state
becomes: position integral = - position error input; last command = last action input; the slow balance-pitch bias =
the runtime's pitch trim, adapted outside the policy (spec-side helper, as the friction compensation); the slip
protection's speed follower is left out. Hips: the angle of the commanded height, both legs."""
import json
import os
import sys
import numpy as np
from microchick.policy import spec as S
from microchick import geometry as P


def hip_table(n=41):
    h = np.linspace(S.H_MIN, S.H_MAX, n)
    return h, np.array([P.joint_angles(P.leg_pose((S.R_W - x) * 1000.0))["hip"] for x in h])


class LqrTeacher:
    """__call__(obs (..., 21)) -> action (..., 4), like spec.NpPolicy."""
    obs_dim = S.OBS_DIM + S.POS_DIM
    profile = "teacher"

    def __init__(self, gains, pitch0=None):
        g = gains if isinstance(gains, dict) else json.load(open(gains))
        self.g, self.K = g, np.array(g["K"], float)
        self.pitch0 = g["pitch0"] if pitch0 is None else pitch0
        self.hz = int(g.get("hz", 100))      # rate the gains were designed for
        self.h_tab, self.hip_tab = hip_table()
        ph = g.get("pitch0_h")               # balance pitch of the model against height, relative to the stand height
        self.ph = (np.array(ph["h"], float), np.array(ph["dpitch"], float)) if ph else None

    def __call__(self, o):
        o = np.asarray(o, np.float64)
        g = self.g
        K = self.K
        pitch = np.arctan2(o[..., 0], -o[..., 2])
        w = o[..., 3:6] / 0.25
        dwhl = o[..., 10:12] / 0.05
        vx, wz, h = o[..., 12] * S.VX_MAX, o[..., 13] * S.WZ_MAX, o[..., 14] / 20.0 + S.H_STAND
        a_prev = np.clip(o[..., 15:19], -1.0, 1.0)
        ex, eyaw = o[..., 19] * S.POS_X_MAX, o[..., 20] * S.POS_YAW_MAX
        v = g["r"] * (0.5 * (dwhl[..., 0] + dwhl[..., 1]) + w[..., 1])
        ev = np.clip(v - vx, -g["v_clip"], g["v_clip"])
        p = np.clip(-ex, -g["p_max"], g["p_max"])
        u_prev = S.TPK_W * 0.5 * (a_prev[..., 2] + a_prev[..., 3])
        pitch0 = self.pitch0 + (np.interp(h, *self.ph) if self.ph else 0.0)
        u = np.clip(
            -(K[0] * (pitch - pitch0) + K[1] * w[..., 1] + K[2] * p + K[3] * ev + K[4] * u_prev),
            -g["u_max"],
            g["u_max"],
        )
        d = np.clip(g["k_yaw"] * (wz - w[..., 2]) + g["ki_yaw"] * eyaw, -g["d_max"], g["d_max"])
        hip = (np.interp(h, self.h_tab, self.hip_tab) - S.HIP_STAND) / S.HIP_SCALE
        return np.stack([hip, hip, (u - d) / S.TPK_W, (u + d) / S.TPK_W], -1)


def main():
    """python -m microchick.policy.teacher GAINS.json [envs] [secs]: the teacher alone in the training env
    (CHICK_PROFILE=v9), random
    commands and pushes as in training - the numbers a trained policy has to beat."""
    os.environ.setdefault("CHICK_PROFILE", "v9")
    from microchick.simulation import env as CE
    from microchick.simulation.env import ChickEnv
    pol = LqrTeacher(sys.argv[1])
    assert abs(pol.hz * CE.DT - 1.0) < 1e-9, (
        "gains for %d Hz, env at %g s: set CHICK_PROFILE (v9 = 100 Hz, v10 = 200 Hz)" % (pol.hz, CE.DT)
    )
    n, secs = int(sys.argv[2]) if len(sys.argv) > 2 else 256, float(sys.argv[3]) if len(sys.argv) > 3 else 60.0
    env = ChickEnv(n_envs=n, n_threads=int(os.environ.get("THREADS", 8)), seed=3)
    o = env.obs()
    acc = dict(r=[], fell=0, x=[], v=[], w=[], h=[], q=[], wm=[], xs=[], st=[])
    for k in range(int(round(secs / CE.DT))):
        o, r, d, info, _ = env.step(pol(o))
        acc["r"].append(r.mean())
        acc["fell"] += int(info["fell"].sum())
        for a, b in (("x", "x_err"), ("v", "v_err"), ("w", "w_err"), ("h", "h_err")):
            acc[a].append(info[b].mean())
        st = info["still"]
        if st.any():
            acc["q"].append(info["still_q"][st].mean())
            acc["wm"].append(info["still_w"][st].mean())
            acc["xs"].append(info["x_err"][st].mean())
        acc["st"].append(st.mean())
    print(
        "teacher in the training env (%d x %.0f s): reward %.4f per step | falls/100s %.2f | v_err %.3f  w_err %.3f  "
        "h_err %.1f mm  x_err %.3f m"
        % (
            n,
            secs,
            np.mean(acc["r"]),
            acc["fell"] / (n * secs) * 100,
            np.mean(acc["v"]),
            np.mean(acc["w"]),
            np.mean(acc["h"]) * 1000,
            np.mean(acc["x"]),
        )
    )
    print(
        "  at stand commands (%.0f %% of the time): pitch rate %.3f rad/s, wheel speed %.2f rad/s, "
        "position error %.1f mm (mean |.|)"
        % (100 * np.mean(acc["st"]), np.mean(acc["q"]), np.mean(acc["wm"]), 1000 * np.mean(acc["xs"]))
    )
    env.close()


if __name__ == "__main__":
    main()
