"""Policy interface shared by the training env (src/microchick/simulation/env.py) and the robot runtime
(microchick.control): constants, the
observation scaling and the action -> motor command mapping. numpy + microchick.geometry only (no MuJoCo), so it runs on
the K1. tests/cases/test_spec.py checks that microchick.simulation.env.ChickEnv observations and actions use
exactly this."""

import math

import numpy as np

from microchick import geometry as P

DT_PHYS, DECIM = 0.001, 10
DT = DT_PHYS * DECIM                       # policy period, s
HIP_KP, HIP_KV = 30.0, 0.8                 # hip servo = motor MIT kp (Nm/rad) / kd (Nm s/rad)
HIP_FORCE = 3.0                            # hip torque limit in the model, Nm
HIP_SCALE = 0.5                            # action 1 -> 0.5 rad from the stand angle
H_MIN, H_MAX, H_STAND = 0.112, 0.18, 0.1325  # hip-axis height commands (m)
VX_MAX, WZ_MAX = 0.8, 2.0
TPK_W = P.H3510["tpk"]                     # wheel torque peak, Nm
W0_W = P.H3510["rpm0"] * 2 * math.pi / 60.0  # wheel no-load speed, rad/s
HIP_STAND = P.joint_angles(P.STAND)["hip"]
_a, _b = P.joint_angles(P.leg_pose(P.Z_EXT))["hip"], P.joint_angles(P.leg_pose(P.Z_CROUCH))["hip"]
HIP_LO, HIP_HI = min(_a, _b), max(_a, _b)
OBS_DIM, ACT_DIM = 19, 4
# Position-aware policies add odometry errors in forward displacement (m)
# and yaw (rad) to compensate for drift from pitch and mounting offsets.
POS_DIM = 2
R_W = P.R_WHEEL / 1000.0                   # wheel radius, m
TRACK = 0.163                              # distance between the wheels, m (model: 0.1631)
POS_X_MAX, POS_YAW_MAX = 0.25, 0.8         # the error shown to the policy stops here; the reference is dragged along


def build_obs(g_b, w_b, hip, dhip, dwhl, cmd, act, pos=None):
    """g_b: gravity direction in the body frame (3), w_b: body rates rad/s (3), hip angles / rates (2), wheel rates (2),
    cmd = (vx m/s, wz rad/s, h m), act = last action (4), pos = position error from pos_step (2; policies with
    OBS_DIM + POS_DIM inputs only). Arrays may carry a leading batch axis."""
    g_b, w_b, hip, dhip, dwhl, cmd, act = (
        np.asarray(x, dtype=np.float64) for x in (g_b, w_b, hip, dhip, dwhl, cmd, act)
    )
    c = np.stack([cmd[..., 0] / VX_MAX, cmd[..., 1] / WZ_MAX, (cmd[..., 2] - H_STAND) * 20.0], -1)
    parts = [g_b, w_b * 0.25, (hip - HIP_STAND) / HIP_SCALE, dhip * 0.1, dwhl * 0.05, c, act]
    if pos is not None:
        parts.append(np.asarray(pos, dtype=np.float64) / [POS_X_MAX, POS_YAW_MAX])
    return np.concatenate(parts, -1).astype(np.float32)


def odometry(whl, g_b):
    """(forward m, yaw rad) from the wheel angles (rad, forward +, not wrapped) and the gravity direction in the body
    frame: a wheel's turn against the floor = its turn against the body + the body's pitch. The leg's own motion
    (height changes) is left out: about 1 cm per height change."""
    whl, g_b = np.asarray(whl, dtype=np.float64), np.asarray(g_b, dtype=np.float64)
    pitch = np.arctan2(g_b[..., 0], -g_b[..., 2])
    return np.stack([R_W * (0.5 * (whl[..., 0] + whl[..., 1]) + pitch), R_W * (whl[..., 1] - whl[..., 0]) / TRACK], -1)


def pos_step(ref, odo, vx, wz, dt):
    """One policy step of the position reference: it moves by the command, and stays within POS_X_MAX / POS_YAW_MAX
    of the odometry. -> (new reference, error = reference - odometry); all (..., 2)."""
    lim = np.array([POS_X_MAX, POS_YAW_MAX])
    e = np.clip(
        np.asarray(ref) + np.stack([np.asarray(vx, dtype=np.float64), np.asarray(wz, dtype=np.float64)], -1) * dt - odo,
        -lim,
        lim,
    )
    return odo + e, e


def action_to_command(a, dwhl):
    """Clipped action -> hip position targets (rad) and wheel torques (Nm, capped by the H3510 torque-speed line)."""
    a = np.clip(np.asarray(a, dtype=np.float64), -1.0, 1.0)
    hip_t = np.clip(HIP_STAND + HIP_SCALE * a[..., 0:2], HIP_LO, HIP_HI)
    tau = TPK_W * a[..., 2:4]
    return a, hip_t, tau


def wheel_cap(tau, w):
    cap = np.where(tau * w > 0, TPK_W * np.clip(1.0 - np.abs(w) / W0_W, 0.0, 1.0), TPK_W)
    return np.clip(tau, -cap, cap)


# ---- scalar versions for the robot loop (numpy per-call overhead dominates on the K1); test_spec checks equality
def obs_list(g_b, w_b, hip, dhip, dwhl, cmd, act, pos=None):
    """Same as build_obs for one robot, from plain sequences; one numpy call."""
    return np.array([*g_b, *(x * 0.25 for x in w_b), *((h - HIP_STAND) / HIP_SCALE for h in hip),
                     *(x * 0.1 for x in dhip), *(x * 0.05 for x in dwhl),
                     cmd[0] / VX_MAX, cmd[1] / WZ_MAX, (cmd[2] - H_STAND) * 20.0, *act,
                     *(() if pos is None else (pos[0] / POS_X_MAX, pos[1] / POS_YAW_MAX))], dtype=np.float32)


# Low-pass mean wheel torque to compensate for stiction without amplifying fast oscillations.
FRIC_TAU, FRIC_EPS, FRIC_HZ = 0.011, 0.004, 2.0


def fric_step(uf, u, dt, tau=FRIC_TAU, eps=FRIC_EPS, hz=FRIC_HZ):
    """uf: low-passed mean wheel command so far, u: mean wheel command now (N m). -> (new uf, torque to add to both
    wheels). Floats or arrays."""
    uf = uf + (u - uf) * dt / (1.0 / (2.0 * math.pi * hz) + dt)
    return uf, tau * np.clip(uf / eps, -1.0, 1.0)


def fric_step_1(uf, u, dt, tau=FRIC_TAU, eps=FRIC_EPS, hz=FRIC_HZ):
    """Same as fric_step for one robot, plain floats."""
    uf = uf + (u - uf) * dt / (1.0 / (2.0 * math.pi * hz) + dt)
    return uf, tau * min(max(uf / eps, -1.0), 1.0)


# Blend into signed rolling friction above w0 to limit loop gain while the wheels turn.
FRIC_WT, FRIC_WS = 0.1, 0.5
FRIC_W = (0.6, 1.0)  # Transition threshold and width in rad/s.


def fric_turn(m, c, dwhl, dt, tau, w0, w1):
    """m: (..., 2) averaged |wheel speed| so far, c: (...) compensation from fric_step, dwhl: (..., 2) wheel speeds
    (rad/s). -> (new m, (..., 2) torque to add per wheel)."""
    m = m + (np.abs(dwhl) - m) * dt / (FRIC_WT + dt)
    k = np.clip((m - w0) / w1, 0.0, 1.0)
    return m, (1.0 - k) * np.asarray(c)[..., None] + k * tau * np.clip(np.asarray(dwhl) / FRIC_WS, -1.0, 1.0)


def fric_turn_1(m, c, dwhl, dt, tau, w0, w1):
    """Same as fric_turn for one robot, plain floats and lists."""
    m = [m[i] + (abs(dwhl[i]) - m[i]) * dt / (FRIC_WT + dt) for i in (0, 1)]
    out = []
    for i in (0, 1):
        k = min(max((m[i] - w0) / w1, 0.0), 1.0)
        out.append((1.0 - k) * c + k * tau * min(max(dwhl[i] / FRIC_WS, -1.0), 1.0))
    return m, out


# Balance-pitch trim that adapts by itself (the LQR's "bias", src/microchick/policy/lqr.py): the policy is shown
# the pitch reduced by
# the trim, and the trim follows the position error slowly - a robot whose balance pitch differs from the model's
# (10.9 deg vs 8.6) then stands on the spot instead of holding a constant offset. Outside the policy, like the
# friction compensation; the same code runs in the training env (v9) and in src/microchick/control/controller.py
# (--auto-trim).
# Only while the command is "stand" (vx = wz = 0) and on an error kept within TRIM_EX: the position lag while driving
# and the roll-out after a release are the lean the robot needs, not a wrong balance pitch.
TRIM_K, TRIM_MAX, TRIM_EX = 0.12, math.radians(6.0), 0.05     # rad per (m s) as lqr_design's k_bias; rad; m


def trim_step(trim, ex, vx, wz, dt, k=TRIM_K):
    """trim (rad), ex = position error (reference - odometry, m), vx / wz = the command -> new trim. Floats or
    arrays."""
    still = (np.asarray(vx) == 0) & (np.asarray(wz) == 0)
    return np.clip(trim + still * k * np.clip(ex, -TRIM_EX, TRIM_EX) * dt, -TRIM_MAX, TRIM_MAX)


def trim_step_1(trim, ex, vx, wz, dt, k=TRIM_K):
    if vx != 0 or wz != 0:
        return trim
    return min(max(trim + k * min(max(ex, -TRIM_EX), TRIM_EX) * dt, -TRIM_MAX), TRIM_MAX)


# Limit implied acceleration to reject wheel slip and chatter before policy inference.
V_AMAX = 1.0                                        # m/s2, lqr_design's a_max


def vfollow_step(vf, dwhl, wy, dt, a_max=V_AMAX):
    """Arrays: vf (...), dwhl (..., 2), wy (...). -> (new vf, (..., 2) wheel speeds to show the policy)."""
    v_raw = R_W * (0.5 * (dwhl[..., 0] + dwhl[..., 1]) + wy)
    vf = vf + np.clip(v_raw - vf, -a_max * dt, a_max * dt)
    return vf, dwhl + ((vf - v_raw) / R_W)[..., None]


def vfollow_step_1(vf, dwhl, wy, dt, a_max=V_AMAX):
    """vf: followed speed so far (m/s), dwhl: wheel speeds (rad/s), wy: pitch rate (rad/s).
    -> (new vf, wheel speeds to show the policy: both shifted so that their mean + pitch rate gives vf)."""
    v_raw = R_W * (0.5 * (dwhl[0] + dwhl[1]) + wy)
    vf = vf + min(max(v_raw - vf, -a_max * dt), a_max * dt)
    d = (vf - v_raw) / R_W
    return vf, [dwhl[0] + d, dwhl[1] + d]


def trim_gravity(g_b, trim):
    """gravity direction (..., 3) as the policy is shown it: turned nose-up by trim (..., )."""
    g_b = np.asarray(g_b, dtype=np.float64)
    ct, sn = np.cos(trim), np.sin(trim)
    return np.stack([g_b[..., 0] * ct + g_b[..., 2] * sn, g_b[..., 1], g_b[..., 2] * ct - g_b[..., 0] * sn], -1)


def odometry_1(whl, g_b):
    """Same as odometry for one robot -> [forward m, yaw rad]."""
    return [R_W * (0.5 * (whl[0] + whl[1]) + math.atan2(g_b[0], -g_b[2])), R_W * (whl[1] - whl[0]) / TRACK]


def pos_step_1(ref, odo, vx, wz, dt):
    """Same as pos_step for one robot -> (reference list, error list)."""
    ex = min(max(ref[0] + vx * dt - odo[0], -POS_X_MAX), POS_X_MAX)
    ey = min(max(ref[1] + wz * dt - odo[1], -POS_YAW_MAX), POS_YAW_MAX)
    return [odo[0] + ex, odo[1] + ey], [ex, ey]


def command_list(a):
    """Same as action_to_command for one robot: -> (clipped action list, hip targets list, wheel torques list)."""
    a = [min(max(float(x), -1.0), 1.0) for x in a]
    hip_t = [min(max(HIP_STAND + HIP_SCALE * x, HIP_LO), HIP_HI) for x in a[0:2]]
    return a, hip_t, [TPK_W * x for x in a[2:4]]


def wheel_cap_1(tau, w):
    """Same as wheel_cap for one wheel."""
    cap = TPK_W * min(max(1.0 - abs(w) / W0_W, 0.0), 1.0) if tau * w > 0 else TPK_W
    return min(max(tau, -cap), cap)


class NpPolicy:
    """Actor MLP from policy.npz (train.py): running-norm clip 5, ELU hidden layers, linear output."""
    def __init__(self, path):
        z = np.load(path)
        self.mean, self.var = z["obs_mean"], z["obs_var"]
        idx = sorted({int(k.split(".")[1]) for k in z.files if k.startswith("actor.")})
        self.layers = [(z["actor.%d.weight" % i], z["actor.%d.bias" % i]) for i in idx]
        self.obs_dim = self.layers[0][0].shape[1]          # OBS_DIM, or OBS_DIM + POS_DIM (v7: position error inputs)
        self.profile = str(z["profile"]) if "profile" in z.files else None  # training profile, if present
        self.hz = int(z["hz"]) if "hz" in z.files else 100  # policy rate it was trained at (v10: 200)
        assert self.obs_dim in (OBS_DIM, OBS_DIM + POS_DIM) and self.layers[-1][0].shape[0] == ACT_DIM, path

    def __call__(self, o):
        x = np.clip((o - self.mean) / np.sqrt(self.var + 1e-8), -5.0, 5.0)
        for j, (W, b) in enumerate(self.layers):
            x = x @ W.T + b
            if j < len(self.layers) - 1:
                x = np.where(x > 0, x, np.expm1(np.minimum(x, 0)))
        return x
