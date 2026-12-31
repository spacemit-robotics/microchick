"""Compare microchick.policy.spec with microchick.simulation.env.ChickEnv.

Check observations without sensor noise or bias, and actuator commands
without torque ripple or wheel gain variation."""
import math

import numpy as np


from microchick.simulation import env as CE
from microchick.policy import spec as S


class _NoNoise:
    def __init__(self, rng):
        self.rng = rng

    def normal(self, loc, sd, size=None):
        return np.zeros(size)

    def __getattr__(self, k):
        return getattr(self.rng, k)


def main():
    for k in (
        "DT_PHYS",
        "DECIM",
        "HIP_KP",
        "HIP_KV",
        "HIP_SCALE",
        "H_MIN",
        "H_MAX",
        "VX_MAX",
        "WZ_MAX",
        "TPK_W",
        "W0_W",
    ):
        assert getattr(S, k) == getattr(CE, k) or (k == "DECIM" and CE.PROFILE in ("v10", "v11")), (
            k
        )  # v10: 200 Hz policy
    env = CE.ChickEnv(n_envs=16, n_threads=2, seed=3, randomize=True, push=False)
    assert (
        abs(env.hip_stand - S.HIP_STAND) < 1e-12
        and abs(env.hip_lo - S.HIP_LO) < 1e-6
        and abs(env.hip_hi - S.HIP_HI) < 1e-6
    )
    rng = np.random.default_rng(0)
    env.whl_gain[:] = 1.0
    worst_obs = worst_ctl = 0.0
    for it in range(30):
        a = rng.uniform(-1.3, 1.3, (16, 4))
        # controls the env passes to the rollout
        seen = {}
        orig = env.ro.rollout
        def grab(models, datas, state, control, nstep):
            seen["c"] = control.copy()
            return orig(models, datas, state, control, nstep=nstep)
        env.ro.rollout = grab
        s0 = env.measure(env.state)
        env.realism = False
        env.act_delay[:] = 0
        uf0, m0, vf0 = env.fric_uf.copy(), env.fric_m.copy(), env.vf.copy()
        env.obs_delay[:] = 0
        env.gyro_gain[:] = 1.0
        env.gyro_bias[:] = 0  # the follower (v11) runs inside the step
        env.step(a)
        env.ro.rollout = orig
        _, hip_t, tau = S.action_to_command(a, s0["dwhl"])
        if CE.FRIC_COMP:                       # as control.py: on top of the policy's wheel torques, before the cap
            comp = S.fric_step(uf0, tau.mean(1), CE.DT)[1]
            tau = tau + (
                S.fric_turn(m0, comp, s0["dwhl"], CE.DT, S.FRIC_TAU, *CE.FRIC_TURN)[1]
                if CE.FRIC_TURN
                else comp[:, None]
            )
        tau = S.wheel_cap(tau, s0["dwhl"])
        worst_ctl = max(worst_ctl, np.abs(seen["c"][:, -1, :] - np.c_[hip_t, tau]).max())
        # observation without noise / bias / delay
        env.realism = False
        env.obs_delay[:] = 0
        env.att_bias[:] = 0
        env.gyro_bias[:] = 0
        env.hip_off[:] = 0
        real_rng, env.rng = env.rng, _NoNoise(env.rng)
        o_env = env.obs()
        env.rng = real_rng
        s = env.measure(env.hist[:, -1])
        g_shown = S.trim_gravity(s["g_b"], env.trim) if CE.AUTO_TRIM else s["g_b"]      # as control.py with auto_trim
        dw_shown = s["dwhl"]
        if CE.V_FOLLOW:  # Shift wheel speeds to match the speed follower, limited to a_max * dt per step.
            # (an env that fell in this step starts its follower again from zero)
            dw_shown = s["dwhl"] + env.vf_d[:, None]
            assert np.abs(S.R_W * (dw_shown.mean(1) + s["w_b"][:, 1]) - env.vf).max() < 1e-9
            assert np.minimum(np.abs(env.vf - vf0), np.abs(env.vf)).max() <= CE.V_FOLLOW * CE.DT + 1e-12
        o_spec = S.build_obs(g_shown, s["w_b"], s["hip"], s["dhip"], dw_shown, env.cmd, env.act,
                             pos=env.pos_err if CE._POS else None)
        assert o_env.shape[1] == env.obs_dim == S.OBS_DIM + (S.POS_DIM if CE._POS else 0)
        if CE._POS:  # the reference follows the command and never leaves the window around the odometry
            assert (
                np.abs(env.pos_err[:, 0]).max() <= S.POS_X_MAX + 1e-12
                and np.abs(env.pos_err[:, 1]).max() <= S.POS_YAW_MAX + 1e-12
            )
        worst_obs = max(worst_obs, np.abs(o_env - o_spec).max())
    print(
        "profile %s, %d inputs: max |obs env - spec| %.3g, max |control env - spec| %.3g"
        % (CE.PROFILE, env.obs_dim, worst_obs, worst_ctl)
    )
    assert worst_obs < 1e-6 and worst_ctl < 1e-6   # env clips hips at the XML ctrlrange (6 digits)
    scalar_check()
    print("SPEC OK (incl. the robot loop's scalar versions)")


def scalar_check():
    """obs_list / command_list / wheel_cap_1 (robot loop) == build_obs / action_to_command / wheel_cap."""
    rng_s = np.random.default_rng(7)
    for _ in range(2000):
        g, w, hip, dhip, dwhl = (rng_s.normal(size=k) for k in (3, 3, 2, 2, 2))
        dwhl = dwhl * 80.0
        cmd, act = rng_s.uniform(-1, 1, 3) * [0.8, 2.0, 0.05] + [0, 0, 0.14], rng_s.uniform(-1.3, 1.3, 4)
        o1 = S.build_obs(g, w, hip, dhip, dwhl, cmd, act)
        o2 = S.obs_list(g.tolist(), w.tolist(), hip.tolist(), dhip.tolist(), dwhl.tolist(), cmd.tolist(), act.tolist())
        assert o2.dtype == o1.dtype and np.array_equal(o1, o2), (o1, o2)
        a1, h1, t1 = S.action_to_command(act, dwhl)
        a2, h2, t2 = S.command_list(act.tolist())
        assert np.array_equal(a1, a2) and np.array_equal(h1, h2) and np.array_equal(t1, t2)
        c1 = S.wheel_cap(t1, dwhl)
        c2 = [S.wheel_cap_1(t2[i], float(dwhl[i])) for i in range(2)]
        assert np.array_equal(c1, c2), (c1, c2)
        # position inputs (v7)
        whl, ref, vx, wz = (
            rng_s.normal(size=2) * 30.0,
            rng_s.normal(size=2) * 0.3,
            rng_s.uniform(-0.8, 0.8),
            rng_s.uniform(-2, 2),
        )
        od1, od2 = S.odometry(whl, g), S.odometry_1(whl.tolist(), g.tolist())
        assert np.allclose(od1, od2, rtol=0, atol=1e-12), (od1, od2)
        r1, e1 = S.pos_step(ref, od1, vx, wz, S.DT)
        r2, e2 = S.pos_step_1(ref.tolist(), od2, vx, wz, S.DT)
        assert np.allclose(r1, r2, rtol=0, atol=1e-12) and np.allclose(e1, e2, rtol=0, atol=1e-12)
        assert abs(e1[0]) <= S.POS_X_MAX and abs(e1[1]) <= S.POS_YAW_MAX and np.allclose(r1 - od1, e1)
        t1, t2 = (
            S.trim_step(ref[0] * 0.3, e1[0], 0.0, 0.0, 0.01),
            S.trim_step_1(float(ref[0]) * 0.3, float(e1[0]), 0.0, 0.0, 0.01),
        )
        assert (
            S.trim_step_1(0.01, 0.02, 0.1, 0.0, 0.01) == 0.01
            and float(S.trim_step(0.01, 0.02, 0.0, -0.3, 0.01)) == 0.01
        )
        assert abs(t1 - t2) < 1e-15 and abs(t1) <= S.TRIM_MAX
        gt = S.trim_gravity(g, t1)
        assert (
            abs(math.atan2(gt[0], -gt[2]) - (math.atan2(g[0], -g[2]) - t1)) < 1e-9 or abs(g[1]) > 1e-12
        )  # pitch reduced by the trim (zero roll)
        f1, f2 = S.fric_step(ref[0] * 0.05, vx * 0.02, 0.005), S.fric_step_1(float(ref[0]) * 0.05, vx * 0.02, 0.005)
        assert np.allclose(f1, f2, rtol=0, atol=1e-15) and abs(f1[1]) <= S.FRIC_TAU
        m0 = np.abs(rng_s.normal(size=2)) * 1.5
        m1, c1 = S.fric_turn(m0, f1[1], dwhl * 0.2, 0.005, S.FRIC_TAU, 0.6, 1.0)
        m2, c2 = S.fric_turn_1(m0.tolist(), float(f2[1]), (dwhl * 0.2).tolist(), 0.005, S.FRIC_TAU, 0.6, 1.0)
        assert (
            np.allclose(m1, m2, rtol=0, atol=1e-15)
            and np.allclose(c1, c2, rtol=0, atol=1e-15)
            and np.abs(c1).max() <= S.FRIC_TAU + 1e-15
        )
        _, c0 = S.fric_turn_1(
            [0.0, 0.0], float(f2[1]), [0.3, -0.3], 0.005, S.FRIC_TAU, 0.6, 1.0
        )  # wheels at rest: as fric_step
        assert c0 == [float(f2[1])] * 2
        _, c9 = S.fric_turn_1(
            [3.0, 3.0], float(f2[1]), [3.0, -3.0], 0.005, S.FRIC_TAU, 0.6, 1.0
        )  # turning on the spot: +-tau
        assert c9 == [S.FRIC_TAU, -S.FRIC_TAU]
        v1, d1 = S.vfollow_step(ref[0] * 0.3, dwhl, w[1], 0.005)
        v2, d2 = S.vfollow_step_1(float(ref[0]) * 0.3, dwhl.tolist(), float(w[1]), 0.005)
        assert (
            abs(v1 - v2) < 1e-15
            and np.allclose(d1, d2, rtol=0, atol=1e-12)
            and abs(v1 - ref[0] * 0.3) <= S.V_AMAX * 0.005 + 1e-15
        )
        assert abs(S.R_W * (d1.mean() + w[1]) - v1) < 1e-12  # what the policy is shown moves at the followed speed
        o1 = S.build_obs(g, w, hip, dhip, dwhl, cmd, act, pos=e1)
        o2 = S.obs_list(
            g.tolist(), w.tolist(), hip.tolist(), dhip.tolist(), dwhl.tolist(), cmd.tolist(), act.tolist(), pos=e2
        )
        assert o1.shape == (S.OBS_DIM + S.POS_DIM,) and np.array_equal(o1, o2), (o1, o2)


if __name__ == "__main__":
    main()
