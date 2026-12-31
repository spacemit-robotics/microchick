"""LQR gains for src/microchick/policy/lqr.py from the MuJoCo model (PC: MuJoCo + SciPy).
    python tools/analysis/lqr_design.py [--build skeleton] [--out config/lqr/skeleton.json]
Planar model, hips locked: body (everything but the wheels; mass mb, centre of mass l above the axle, inertia Ib about
it) on two wheels (mass mw, inertia Jw about the axle, rotor armature Ja and joint damping b act on the wheel angle
against the body). Coordinates: phi = wheel angle in the world (x = r phi), theta = body pitch from the balance pose.
    [ (mb + mw) r2 + Jw + Ja    mb r l - Ja      ] [phi'']   [  T - b (phi' - theta')                 ]
    [ mb r l - Ja               mb l2 + Ib + Ja  ] [theta''] = [ -T + b (phi' - theta') + mb g l theta ]
T = torque of both wheel motors. Discretised at the I/O rate with one tick of command delay (state 5 = last u)."""
import argparse
import json
import math
import os

import numpy as np




WEIGHTS = dict(th=0.10, dth=1.5, p=0.15, v=0.5, u=0.03)      # "one unit" of each state / of the torque in the cost
FIRM = dict(WEIGHTS, u=0.05)                                 # stiffer set (config/lqr/<build>-firm.json)
# sweep in the simulator (friction 0.15-0.6, hand-over +-6 deg, 8 ms command delay, pushes, lifted start): u 0.08
# and above spins the wheels on poor grip, 0.05 and 0.03 stay up and calm (0.05: one case of friction 0.15 reaches
# 41 rad/s); without the limits below every set
# runs away once a wheel slips (the speed and position gains feed on the spinning wheel).


def model_params(build="skeleton"):
    from microchick.simulation.backend import Sim
    sim = Sim(build=build)
    m, d = sim.m, sim.d
    jw = [m.joint(n).id for n in ("wheel_l", "wheel_r")]
    wb = [int(m.jnt_bodyid[j]) for j in jw]
    a = d.xaxis[jw[0]] / np.linalg.norm(d.xaxis[jw[0]])                # axle direction
    axle = np.mean([d.xanchor[j] for j in jw], axis=0)

    def about_axis(b, c):
        R = d.ximat[b].reshape(3, 3)
        Iw = R @ np.diag(m.body_inertia[b]) @ R.T
        rr = d.xipos[b] - c
        return float(a @ Iw @ a + m.body_mass[b] * (rr @ rr - (rr @ a) ** 2))
    body = [b for b in range(1, m.nbody) if b not in wb]
    mb = float(m.body_mass[body].sum())
    com = (m.body_mass[body, None] * d.xipos[body]).sum(0) / mb
    rc = com - axle
    rc = rc - (rc @ a) * a
    com_height = float(np.linalg.norm(rc))
    Ib = sum(about_axis(b, com) for b in body)
    mw = float(m.body_mass[wb].sum())
    Jw = sum(about_axis(b, axle) for b in wb)
    dofs = [int(m.jnt_dofadr[j]) for j in jw]
    Ja = float(m.dof_armature[dofs].sum())
    bw = float(m.dof_damping[dofs].sum())
    lean = math.degrees(
        math.atan2(math.hypot(rc[0], rc[1]), rc[2])
    )  # centre of mass off the vertical in the start pose
    return dict(
        mb=mb,
        l=com_height,
        Ib=Ib,
        mw=mw,
        Jw=Jw,
        Ja=Ja,
        b=bw,
        r=float(sim.m.geom_size[m.geom("c_wheel_l").id][0]),
        start_lean_deg=lean,
        total=float(m.body_mass.sum()),
    )


def linear(P):
    mb, com_height, Ib, mw, Jw, Ja, b, r = (P[k] for k in ("mb", "l", "Ib", "mw", "Jw", "Ja", "b", "r"))
    M = np.array(
        [
            [(mb + mw) * r * r + Jw + Ja, mb * r * com_height - Ja],
            [mb * r * com_height - Ja, mb * com_height * com_height + Ib + Ja],
        ]
    )
    Mi = np.linalg.inv(M)
    # q = [phi, theta]; forces = Fq q + Fd q' + Fu u (u = torque per wheel, T = 2 u)
    Fq = np.array([[0.0, 0.0], [0.0, mb * 9.81 * com_height]])
    Fd = np.array([[-b, b], [b, -b]])
    Fu = np.array([2.0, -2.0])
    # state z = [theta, theta', p = r phi, v = r phi']
    A = np.zeros((4, 4))
    B = np.zeros((4, 1))
    acc_q, acc_d, acc_u = Mi @ Fq, Mi @ Fd, Mi @ Fu                    # [phi'', theta''] from q, q', u
    A[0, 1] = 1.0
    A[2, 3] = 1.0
    # theta'' row
    A[1, 0] = acc_q[1, 1]
    A[1, 1] = acc_d[1, 1]
    A[1, 3] = acc_d[1, 0] / r
    B[1, 0] = acc_u[1]
    # v' = r phi''
    A[3, 0] = r * acc_q[0, 1]
    A[3, 1] = r * acc_d[0, 1]
    A[3, 3] = acc_d[0, 0]
    B[3, 0] = r * acc_u[0]
    return A, B


def design(P, dt=0.005, weights=WEIGHTS):
    from scipy.linalg import expm, solve_discrete_are
    A, B = linear(P)
    E = expm(np.block([[A, B], [np.zeros((1, 5))]]) * dt)
    Ad, Bd = E[:4, :4], E[:4, 4:5]
    # one tick of delay: z+ = Ad z + Bd u_prev, u_prev+ = u
    Aa = np.block([[Ad, Bd], [np.zeros((1, 5))]])
    Ba = np.r_[np.zeros((4, 1)), [[1.0]]]
    Q = np.diag([1 / weights["th"] ** 2, 1 / weights["dth"] ** 2, 1 / weights["p"] ** 2, 1 / weights["v"] ** 2, 0.0])
    Rm = np.array([[1 / weights["u"] ** 2]])
    S = solve_discrete_are(Aa, Ba, Q, Rm)
    K = np.linalg.solve(Rm + Ba.T @ S @ Ba, Ba.T @ S @ Aa)[0]
    poles = np.linalg.eigvals(Aa - Ba @ K[None, :])
    return K, poles, np.linalg.eigvals(A)


LIMITS = dict(a_max=1.0, v_clip=0.15, p_max=0.08)            # see src/microchick/policy/lqr.py
# RUN limits: wheel overspeed (rad/s), allowed pitch error from balance (rad),
# minimum total hip load (N m) and the load threshold for unsupported standing.
START = dict(w_trip=60.0, start_pitch_max=math.radians(6.0), load_tau_min=0.45, load_tau_free=0.60)


def gains(P, K, pitch0, weights=WEIGHTS, limits=LIMITS, start=START):
    k_bias = abs(K[2] / K[0]) / 3.0  # the pitch bias follows with ~3 s
    return dict(
        K=[float(x) for x in K],
        pitch0=float(pitch0),
        r=P["r"],
        k_bias=float(k_bias),
        bias_max=math.radians(6.0),
        u_max=0.25,
        k_yaw=0.02,
        ki_yaw=0.15,
        d_max=0.06,
        weights=weights,
        model=P,
        **limits,
        **start,
    )


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--build", default="skeleton")
    ap.add_argument(
        "--pitch0-deg",
        type=float,
        default=None,
        help="balance pitch as the IMU reads it; default: found in the simulator by test_lqr.py --fit",
    )
    ap.add_argument("--out", default=None)
    ap.add_argument("--firm", action="store_true")
    a = ap.parse_args()
    P = model_params(a.build)
    wts = FIRM if a.firm else WEIGHTS
    K, poles, ol = design(P, weights=wts)
    print(
        "model (%s): body %.3f kg, centre of mass %.1f mm above the axle, Ib %.2e; "
        "wheels %.3f kg, Jw %.2e + armature %.2e, "
        "damping %.1e; start pose: centre of mass %.2f deg off the vertical; total %.3f kg"
        % (a.build, P["mb"], P["l"] * 1e3, P["Ib"], P["mw"], P["Jw"], P["Ja"], P["b"], P["start_lean_deg"], P["total"])
    )
    print("open loop: falls with %.1f /s (time constant %.0f ms)" % (ol.real.max(), 1e3 / ol.real.max()))
    print("K (pitch, pitch rate, position, speed, last u) =", np.round(K, 4), " |poles| max %.4f" % np.abs(poles).max())
    if a.out:
        assert a.pitch0_deg is not None
        os.makedirs(os.path.dirname(a.out), exist_ok=True)
        json.dump(gains(P, K, math.radians(a.pitch0_deg), weights=wts), open(a.out, "w"), indent=1)
        print("wrote", a.out)
