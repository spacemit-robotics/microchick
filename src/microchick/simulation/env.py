"""Batched MuJoCo environment for the microchick robot (CPU physics, numpy obs, torch-agnostic).

Model: resources/mjcf/chick.xml with the visual meshes stripped (they carry no mass and no contacts),
physics step 1 ms, policy step 10 ms (100 Hz). Hips are position servos (the motor's own MIT-mode PD), wheels are
torque motors with the H3510 torque-speed limit. Observations are what the robot can measure: IMU attitude
(as projected gravity) and gyro, hip encoder angle / speed, wheel speed, commands, last action - with noise.
Track forward speed, yaw rate and body height while balancing against random pushes.
"""
import json
import math
import os
import re

import mujoco
import numpy as np
from mujoco import rollout

from microchick.paths import ROOT

from microchick import geometry as P

from microchick.policy import spec as S

DT_PHYS, DECIM = 0.001, 10
DT = DT_PHYS * DECIM
R_W = P.R_WHEEL / 1000.0
TPK_W, W0_W = P.H3510["tpk"], P.H3510["rpm0"] * 2 * math.pi / 60.0
HIP_KP, HIP_KV = 30.0, 0.8
HIP_SCALE = 0.5            # action 1 -> 0.5 rad from the stand angle
H_MIN, H_MAX = 0.112, 0.18  # hip-axis height commands (m); stand = 0.1325
VX_MAX, WZ_MAX = 0.8, 2.0
# sim-to-real (per episode unless noted); delays in physics steps = ms
OBS_DELAY = (2, 14)        # sensor -> policy age of the measurements
OBS_JITTER = 2             # +- per policy step
ACT_DELAY = (1, 6)         # policy output -> motors
GYRO_BIAS, ATT_BIAS, HIP_OFF, TAU_RIPPLE = 0.03, 0.03, 0.01, 0.05
COM_DX = 0.01              # fore-aft COM shift of the body per variant, +- m
# Profiles select observation layout, randomization and control timing.
# v5/v6 use 19 inputs. v7 adds odometry errors. v8 adds friction, command
# ramps and damping costs. v9 adapts pitch trim and supports the LQR teacher.
PROFILE = os.environ.get("CHICK_PROFILE", "v6")
# v10 runs at 200 Hz. v11 also uses turning friction compensation,
# a wheel speed follower, height slew limits and hip friction.
assert PROFILE in ("v5", "v6", "v7", "v8", "v9", "v10", "v11"), PROFILE
_V6 = PROFILE in ("v6", "v7", "v8", "v9", "v10", "v11")
_POS = PROFILE in ("v7", "v8", "v9", "v10", "v11")
_V8 = PROFILE in ("v8", "v9", "v10", "v11")
_V9 = PROFILE in ("v9", "v10", "v11")
_V11 = PROFILE == "v11"
FRIC_TURN = S.FRIC_W if _V11 else None  # spec.fric_turn after spec.fric_step, as src/microchick/control/controller.py
V_FOLLOW = S.V_AMAX if _V11 else 0.0                               # spec.vfollow_step, m/s2
H_RATE = 0.02 if _V11 else None                                    # m/s, = src/microchick/control/config.py H_RATE
HIP_FRIC, HIP_FRIC_0 = ((0.06, 0.18) if _V11 else None), 0.12      # N m per hip joint, per variant (variant 0: 0.12)
# dof_solref, dof_solimp[0:2] of the hip friction. In this env (1 ms steps, v10bc balancing, height 0.13 -> 0.15 and
# 0.17 -> 0.15): hip error at rest after up minus after down 0.0 mrad with MuJoCo's defaults, 2.5 with (0.99, 0.999),
# 4.5 with these, 4.7 with another nine each; 2 F / kp = 8.0, the robot shows about 8.
HIP_FRIC_HARD = ((0.002, 1.0), (0.999, 0.9999))
if PROFILE in ("v10", "v11"):
    DECIM = 5
    DT = DT_PHYS * DECIM
HIST = 20                                                          # ms of sensor history kept (two 100 Hz steps)
AUTO_TRIM = _V9                                                    # spec.trim_step on the pitch shown to the policy
STILL = 0.45 if _V8 else 0.35 if _POS else 0.2                     # share of the commands that are "stand still"
if _V8:
    ACT_DELAY = (3, 9)
WHEEL_FRIC = (0.005, 0.016) if _V8 else None                       # N m per wheel joint, per variant (variant 0: 0.011)
WHEEL_FRIC_0 = 0.011
FRIC_COMP = _V8  # spec.fric_step on the wheel command, as src/microchick/control/controller.py
CMD_ACC = (1.0, 4.0) if _V8 else None  # m/s2, rad/s2: = src/microchick/control/config.py VX_ACC, WZ_ACC
MASS = (0.85, 1.3) if _V8 else (0.85, 1.15)
STILL_W = float(os.environ.get("CHICK_STILL_W", 1.0 if _V8 else 0.0))   # weight of the stand-still terms
STILL_Q, STILL_WH, STILL_X = 0.15, 0.6, 0.01  # their scales: pitch rate rad/s, wheel speed rad/s, position m
# Restrict noise, friction and delays to the range of the skeleton configuration.
NARROW = os.environ.get("CHICK_NARROW", "0") == "1"
NZ = dict(g=0.02, w=0.02, hip=0.01, dhip=0.02, dwhl=0.02)          # obs noise sd, in obs units
FRICTION = ((0.12, 0.5), (0.5, 1.2)) if _V6 else ((0.5, 1.2),)     # variant k draws from range k % len
START_PITCH = math.radians(8.0) if _V6 else 0.0                    # half of the resets start tilted by up to this
GYRO_GAIN = (0.8, 2.5) if _V6 else (1.0, 1.0)
DHIP_GAIN = (0.8, 2.0) if _V6 else (1.0, 1.0)
NOISE_K = 10.0 if _V6 else 1.0                                     # gyro / hip-speed noise x 1..NOISE_K
if NARROW:
    assert _V8
    GYRO_GAIN, DHIP_GAIN, NOISE_K = (0.9, 1.15), (0.9, 1.15), 1.0
    FRICTION = ((0.5, 1.2),)
    START_PITCH = math.radians(4.0)
    OBS_DELAY, OBS_JITTER, ACT_DELAY = (2, 7), 1, (5, 9)
    MASS = (1.0, 1.3)
    NZ = dict(g=0.003, w=0.01, hip=0.002, dhip=0.01, dwhl=0.005)
if NARROW and _V9:
    # A smaller COM range models a calibrated body with adaptive trim.
    COM_DX, ATT_BIAS = 0.003, 0.01
# Apply smoothness loss to mean actions in PPO rather than noisy clipped samples.
# Optional command and friction overrides:
#  CHICK_VX_CMD=lo,hi   speed commands drawn from lo..hi m/s instead of -VX_MAX..VX_MAX (the input stays command /
# VX_MAX)
#  CHICK_VX_ACC=lo,hi   the command's ramp, m/s2, drawn per episode (src/microchick/control/config.py VX_ACC)
#  CHICK_FRICTION=lo,hi floor grip per variant
#  CHICK_A_LAT=a        |turn command| <= a / |speed command| (m/s2 sideways; the runtime has to do the same)
def _pair(name):
    v = os.environ.get(name)
    return tuple(float(x) for x in v.split(",")) if v else None
VX_CMD = _pair("CHICK_VX_CMD") or (-VX_MAX, VX_MAX)
VX_ACC_R = _pair("CHICK_VX_ACC")
A_LAT = float(os.environ.get("CHICK_A_LAT", 0.0))
if _pair("CHICK_FRICTION"):
    FRICTION = (_pair("CHICK_FRICTION"),)
ACT_RATE = float(os.environ.get("CHICK_ACT_RATE", 0.05 if _V6 else 0.02))
DHIP_PEN = float(os.environ.get("CHICK_DHIP_PEN", 0.0))
# build randomization: share f of the parts in resources/drop_skeleton.json is left out of base_link
# (f = 1: skeleton without shell or face parts; f = 0: full robot). CHICK_BUILD = full |
# skeleton | mix (mix: a third of the variants each full, skeleton, partial; default when randomizing)
BUILDS = ("full", "skeleton", "mix")


def shell_visuals(model):
    """Names of the seven non-contact display parts, independent of the mass model."""
    return [model.geom(i).name for i in range(model.ngeom)
            if model.geom(i).name.startswith("v_cover_")]


def training_xml(path=os.path.join(ROOT, "resources/mjcf/chick.xml")):
    x = open(path).read()
    x = re.sub(r"<mesh [^>]*/>\s*", "", x)                                  # mesh assets
    x = re.sub(r"<geom name=\"v_[^\"]*\" type=\"mesh\"[^>]*/>\s*", "", x)    # visual-only mesh geoms
    x = x.replace('timestep="0.0005"', 'timestep="%g"' % DT_PHYS)
    lo, hi = P.joint_angles(P.leg_pose(P.Z_EXT))["hip"], P.joint_angles(P.leg_pose(P.Z_CROUCH))["hip"]
    for s in ("l", "r"):
        x = x.replace('<motor name="hip_%s" joint="hip_%s" ctrlrange="-3 3"/>' % (s, s),
                      '<position name="hip_%s" joint="hip_%s" kp="%g" kv="%g" ctrlrange="%g %g" forcerange="-3 3" '
                      'forcelimited="true"/>' % (s, s, HIP_KP, HIP_KV, min(lo, hi), max(lo, hi)))
    assert x.count("<position") == 2, "hip actuators not replaced"
    return x


class ChickEnv:
    def __init__(
        self, n_envs=1024, n_threads=16, n_variants=64, seed=0, randomize=True, push=True, xml=None, build=None
    ):
        self.n, self.rng = n_envs, np.random.default_rng(seed)
        self.build = build or os.environ.get("CHICK_BUILD") or ("mix" if randomize else "full")
        assert self.build in BUILDS, self.build
        self.base_model = mujoco.MjModel.from_xml_string(xml or training_xml(), assets={})
        m = self.base_model
        self.nq, self.nv, self.nu = m.nq, m.nv, m.nu
        self.spec = mujoco.mjtState.mjSTATE_FULLPHYSICS
        self.nstate = mujoco.mj_stateSize(m, self.spec)
        off, o = {}, 0
        for k in ("TIME", "QPOS", "QVEL"):
            off[k] = o
            o += mujoco.mj_stateSize(m, getattr(mujoco.mjtState, "mjSTATE_" + k))
        self.i_qpos, self.i_qvel = off["QPOS"], off["QVEL"]
        def jq(j):
            return m.jnt_qposadr[m.joint(j).id]
        def jv(j):
            return m.jnt_dofadr[m.joint(j).id]
        self.q_hip = np.array([jq("hip_l"), jq("hip_r")])
        self.v_hip = np.array([jv("hip_l"), jv("hip_r")])
        self.v_whl = np.array([jv("wheel_l"), jv("wheel_r")])
        self.q_whl = np.array([jq("wheel_l"), jq("wheel_r")])
        self.obs_dim = 19 + (S.POS_DIM if _POS else 0)
        self.hip_stand = P.joint_angles(P.STAND)["hip"]
        self.hip_lo, self.hip_hi = m.actuator_ctrlrange[0]
        self.base_id = m.body("base_link").id
        self.floor = m.geom("floor").id
        # randomized model variants (build / mass / COM / friction / motor strength / servo gains)
        self.randomize = randomize
        self.drop = json.load(open(os.path.join(ROOT, "resources/drop_skeleton.json")))
        M_full, c_full = m.body_mass[self.base_id], m.body_ipos[self.base_id].copy()
        assert abs(M_full - self.drop["base_mass_full"]) < 1e-6, (
            "drop_skeleton.json is stale: rerun training/drop_props.py"
        )
        self.variants, self.whl_gain = [], np.ones(n_variants)
        self.whl_fric = np.full(n_variants, float(m.dof_frictionloss[self.v_whl[0]]))
        self.priv_dim = 25 + (1 if _V8 else 0) + (1 if _V9 else 0)
        self.vpar = np.tile(
            [1.0, 0.0, 0.0, 0.9, 1.0], (n_variants, 1)
        )  # base mass / full, com dx, com dz, friction, hip gain
        self.vf = np.zeros(n_variants)                                  # share of the dropped parts left out
        for k in range(n_variants if randomize else 1):
            mk = mujoco.MjModel.from_xml_string(xml or training_xml(), assets={})
            f = dict(full=0.0, skeleton=1.0).get(self.build)
            if f is None:
                f = (0.0, 1.0, self.rng.uniform())[k % 3] if randomize else 0.0
            ms, dc, fr, g = 1.0, np.zeros(3), 0.9, 1.0
            if randomize and k > 0:
                ms = self.rng.uniform(*MASS)
                dc = self.rng.uniform([-COM_DX, -0.004, -0.01], [COM_DX, 0.004, 0.01])
                fr = self.rng.uniform(*FRICTION[k % len(FRICTION)])
                mk.geom_friction[:, 0] = fr          # MuJoCo takes the max of the pair, so set every geom
                g = self.rng.uniform(0.8, 1.2)
                for a in range(2):
                    mk.actuator_gainprm[a, 0] *= g
                    mk.actuator_biasprm[a, 1] *= g
                self.whl_gain[k] = self.rng.uniform(0.85, 1.1)
            if WHEEL_FRIC:
                self.whl_fric[k] = self.rng.uniform(*WHEEL_FRIC) if randomize and k > 0 else WHEEL_FRIC_0
                mk.dof_frictionloss[self.v_whl] = self.whl_fric[k]
            if HIP_FRIC:
                mk.dof_frictionloss[self.v_hip] = self.rng.uniform(*HIP_FRIC) if randomize and k > 0 else HIP_FRIC_0
                for d in self.v_hip:
                    mk.dof_solref[d], mk.dof_solimp[d, 0:2] = HIP_FRIC_HARD
            M, c = self._set_base(mk, f, ms, dc)
            self.vpar[k] = [M / M_full, c[0] - c_full[0], c[2] - c_full[2], fr, g]
            self.vf[k] = f
            # mass / COM / inertia were edited in place: recompute what MuJoCo derives from them at compile time
            # (body_subtreemass, dof_M0, invweight0 - the last ones scale the constraint softness). Missing until
            # the skeleton kept the full robot's 1.515 kg there; effect on the motion
            # about 1 % of pitch rate over 0.3 s.
            mujoco.mj_setConst(mk, mujoco.MjData(mk))
            self.variants.append(mk)
        self.var = self.rng.integers(0, len(self.variants), n_envs)
        self.datas = [mujoco.MjData(m) for _ in range(n_threads)]
        self.ro = rollout.Rollout(nthread=n_threads)
        self.push = push
        self._init_table()
        self.state = np.zeros((n_envs, self.nstate))
        self.hist = np.zeros((n_envs, HIST, self.nstate))            # the last HIST ms, 1 ms apart
        self.obs_delay = np.zeros(n_envs, int)
        self.act_delay = np.zeros(n_envs, int)
        self.gyro_bias = np.zeros((n_envs, 3))
        self.att_bias = np.zeros((n_envs, 3))
        self.hip_off = np.zeros((n_envs, 2))
        self.gyro_gain, self.dhip_gain, self.noise_k = np.ones(n_envs), np.ones(n_envs), np.ones(n_envs)
        self.ctrl_prev = np.zeros((n_envs, 4))
        self.ctrl_prev2 = np.zeros((n_envs, 4))     # the command before that (delays longer than one policy step)
        self.realism = True
        self.act = np.zeros((n_envs, 4))
        self.cmd = np.zeros((n_envs, 3))
        self.cmd_t = np.zeros((n_envs, 3))          # where the command is heading (CMD_ACC), else = cmd
        self.v_fwd = np.zeros(n_envs)  # forward speed after the last step (train.py --teacher-verr)
        self.vx_acc = np.full(
            n_envs, CMD_ACC[0] if CMD_ACC else 0.0
        )  # ramp of the speed command, m/s2 (CHICK_VX_ACC: per episode)
        self.fric_uf = np.zeros(n_envs)             # friction compensation: slow part of the wheel command
        self.fric_m = np.zeros((n_envs, 2))  # ... and each wheel's averaged |speed| (FRIC_TURN)
        # speed follower: followed speed (m/s), shift of the wheel speeds shown (rad/s)
        self.vf, self.vf_d = np.zeros(n_envs), np.zeros(n_envs)
        self.trim = np.zeros(n_envs)                # adapting pitch trim (AUTO_TRIM), rad
        self.t = np.zeros(n_envs)
        self.t_cmd = np.zeros(n_envs)
        self.t_push = np.zeros(n_envs)
        self.max_t = 20.0
        self.dwhl_prev = np.zeros((n_envs, 2))
        self.odo0, self.pos_ref, self.pos_err = np.zeros((n_envs, 2)), np.zeros((n_envs, 2)), np.zeros((n_envs, 2))
        self.reset_idx(np.arange(n_envs))

    def _set_base(self, mk, f, ms, dc):
        """base_link without share f of the dropped parts, then mass x ms (inertia with it) and COM + dc."""
        b = self.base_id
        M0, c0 = float(mk.body_mass[b]), mk.body_ipos[b].copy()
        R = np.zeros(9)
        mujoco.mju_quat2Mat(R, mk.body_iquat[b])
        R = R.reshape(3, 3)
        I0 = R @ np.diag(mk.body_inertia[b]) @ R.T
        Md, cd, Id = f * self.drop["mass"], np.array(self.drop["com"]), f * np.array(self.drop["I"])
        M = M0 - Md
        c = (M0 * c0 - Md * cd) / M
        def par(mass, d):
            return mass * (d @ d * np.eye(3) - np.outer(d, d))
        inertia = (I0 + par(M0, c0 - c) - Id - par(Md, cd - c)) * ms
        ev, V = np.linalg.eigh(inertia)
        assert ev.min() > 0 and ev[0] + ev[1] >= ev[2] * 0.999, (f, ev)
        if np.linalg.det(V) < 0:
            V[:, 0] *= -1
        q = np.zeros(4)
        mujoco.mju_mat2Quat(q, V.flatten())
        mk.body_mass[b], mk.body_ipos[b], mk.body_inertia[b], mk.body_iquat[b] = M * ms, c + dc, ev, q
        return M * ms, c + dc

    # ------------------------------------------------------------ resets
    def _init_table(self):
        """Balanced start states for a range of leg heights (COM above the axle, servos at that angle)."""
        m = self.base_model
        d = mujoco.MjData(m)
        self.table, self.table_axle = [], []
        for z in np.linspace(P.Z_CROUCH - 2, -150.0, 16):
            q = P.joint_angles(P.leg_pose(z))
            mujoco.mj_resetData(m, d)
            for s in ("l", "r"):
                for j in ("hip", "knee", "shoulder"):
                    d.qpos[m.jnt_qposadr[m.joint(f"{j}_{s}").id]] = q[j]
            d.qpos[0:3] = [0, 0, R_W - z / 1000.0]
            d.qpos[3:7] = [1, 0, 0, 0]
            mujoco.mj_kinematics(m, d)
            mb = m.body_mass.copy()
            wid = [m.body("wheel_l").id, m.body("wheel_r").id]
            nonw = [i for i in range(1, m.nbody) if i not in wid]
            com = (mb[nonw, None] * d.xipos[nonw]).sum(0) / mb[nonw].sum()
            axle = d.xpos[wid].mean(0)
            r = com - axle
            th = math.atan2(-r[0], r[2])
            c, s_ = math.cos(th), math.sin(th)
            Ry = np.array([[c, 0, s_], [0, 1, 0], [-s_, 0, c]])
            d.qpos[0:3] = axle + Ry @ (d.qpos[0:3] - axle)
            d.qpos[3:7] = [math.cos(th / 2), 0, math.sin(th / 2), 0]
            d.qpos[2] += 0.0003
            d.ctrl[:] = 0
            d.ctrl[0:2] = q["hip"]
            mujoco.mj_forward(m, d)
            st = np.zeros(self.nstate)
            mujoco.mj_getState(m, d, st, self.spec)
            self.table.append((q["hip"], st))
            self.table_axle.append(axle + [0, 0, 0.0003])

    def reset_idx(self, idx):
        if len(idx) == 0:
            return
        k = self.rng.integers(0, len(self.table), len(idx))
        for j, i in enumerate(idx):
            (_hip, st), axle = self.table[k[j]], self.table_axle[k[j]]
            s = st.copy()
            if START_PITCH and self.rng.random() < 0.5:  # handed over away from the balance pitch: turn about the axle
                dl = self.rng.uniform(-START_PITCH, START_PITCH)
                qp = s[self.i_qpos:self.i_qpos + 7]
                c, s_ = math.cos(dl), math.sin(dl)
                qp[0:3] = axle + np.array([[c, 0, s_], [0, 1, 0], [-s_, 0, c]]) @ (qp[0:3] - axle)
                qn = np.zeros(4)
                mujoco.mju_mulQuat(qn, np.array([math.cos(dl / 2), 0.0, math.sin(dl / 2), 0.0]), qp[3:7].copy())
                qp[3:7] = qn
            qv = s[self.i_qvel:self.i_qvel + self.nv]
            qv[0] += self.rng.normal(0, 0.1)                 # small forward speed
            qv[4] += self.rng.normal(0, 0.3)                 # pitch rate (body frame y)
            self.state[i] = s
        self.var[idx] = self.rng.integers(0, len(self.variants), len(idx))
        self.act[idx] = 0.0
        self.act[idx, 0:2] = ((np.array([self.table[kk][0] for kk in k]) - self.hip_stand) / HIP_SCALE)[:, None]
        self.t[idx] = 0.0
        self.dwhl_prev[idx] = 0.0
        self.hist[idx] = self.state[idx][:, None, :]
        self._pos_reset(idx)
        self.fric_uf[idx] = 0.0
        self.fric_m[idx] = 0.0
        self.ctrl_prev[idx] = 0.0
        self.ctrl_prev[idx, 0:2] = np.array([self.table[kk][0] for kk in k])[:, None]
        self.ctrl_prev2[idx] = self.ctrl_prev[idx]
        n, r = len(idx), self.realism
        self.obs_delay[idx] = self.rng.integers(OBS_DELAY[0], OBS_DELAY[1] + 1, n) if r else 0
        self.act_delay[idx] = self.rng.integers(ACT_DELAY[0], ACT_DELAY[1] + 1, n) if r else 0
        self.gyro_bias[idx] = self.rng.normal(0, GYRO_BIAS, (n, 3)) * r
        self.att_bias[idx] = self.rng.normal(0, ATT_BIAS, (n, 3)) * r
        self.hip_off[idx] = self.rng.normal(0, HIP_OFF, (n, 2)) * r
        if r and _V6:
            self.gyro_gain[idx] = self.rng.uniform(*GYRO_GAIN, n)
            self.dhip_gain[idx] = self.rng.uniform(*DHIP_GAIN, n)
            self.noise_k[idx] = self.rng.uniform(1.0, NOISE_K, n)
        else:
            self.gyro_gain[idx], self.dhip_gain[idx], self.noise_k[idx] = 1.0, 1.0, 1.0
        self.v_fwd[idx] = 0.0  # set down standing (train.py --teacher-verr reads it before the first step)
        self._new_cmd(idx)
        if VX_ACC_R:
            self.vx_acc[idx] = self.rng.uniform(*VX_ACC_R, n)
        if CMD_ACC:                                  # set down standing: the command starts at zero
            self.cmd[idx, 0:2] = 0.0
            self.cmd[idx, 2] = self.cmd_t[idx, 2]    # Initialize height at its target.
        self.t_push[idx] = self.rng.uniform(2.0, 6.0, len(idx))

    def _new_cmd(self, idx):
        n = len(idx)
        c = np.c_[
            self.rng.uniform(VX_CMD[0], VX_CMD[1], n),
            self.rng.uniform(-WZ_MAX, WZ_MAX, n),
            self.rng.uniform(H_MIN, H_MAX, n),
        ]
        still = self.rng.random(n) < STILL
        c[still, 0:2] = 0.0
        self.cmd_t[idx] = c
        if CMD_ACC:
            if not H_RATE:                           # v11: the height moves there at H_RATE (step)
                self.cmd[idx, 2] = c[:, 2]
        else:
            self.cmd[idx] = c
        self.t_cmd[idx] = self.rng.uniform(3.0, 6.0, n)

    # ------------------------------------------------------------ state helpers (vectorized)
    def _parts(self, st):
        qpos = st[:, self.i_qpos:self.i_qpos + self.nq]
        qvel = st[:, self.i_qvel:self.i_qvel + self.nv]
        return qpos, qvel

    @staticmethod
    def _rotmat(q):
        w, x, y, z = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
        return np.stack([np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], -1),
                         np.stack([2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], -1),
                         np.stack([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], -1)], -2)

    def measure(self, st):
        qpos, qvel = self._parts(st)
        Rm = self._rotmat(qpos[:, 3:7])                  # body -> world
        g_b = -Rm[:, 2, :]                                # gravity direction in the body frame
        w_b = qvel[:, 3:6]                                # free joint angular velocity is in the body frame
        v_w = qvel[:, 0:3]
        fx = Rm[:, :, 0].copy()
        fx[:, 2] = 0.0
        fx /= np.linalg.norm(fx, axis=1, keepdims=True) + 1e-9
        v_fwd = (v_w * fx).sum(1)
        wz = (Rm @ w_b[:, :, None])[:, 2, 0]
        return dict(
            qpos=qpos,
            qvel=qvel,
            R=Rm,
            g_b=g_b,
            w_b=w_b,
            v_fwd=v_fwd,
            wz=wz,
            z=qpos[:, 2],
            hip=qpos[:, self.q_hip],
            dhip=qvel[:, self.v_hip],
            dwhl=qvel[:, self.v_whl],
            whl=qpos[:, self.q_whl],
        )

    def _pos_reset(self, idx):
        """The position reference starts where the robot is."""
        s = self.measure(self.state[idx])
        self.odo0[idx] = S.odometry(s["whl"], s["g_b"])
        self.pos_ref[idx], self.pos_err[idx] = 0.0, 0.0
        self.trim[idx] = 0.0
        if V_FOLLOW:                                     # as the robot at RUN: the follower starts from zero speed
            self.vf[idx], sh = S.vfollow_step(0.0, s["dwhl"], s["w_b"][:, 1], DT, V_FOLLOW)
            self.vf_d[idx] = sh[:, 0] - s["dwhl"][:, 0]

    def place(self, idx, st, hip):
        """Put envs into a given state (tests / videos): state, sensor history, last action."""
        self.state[idx] = st
        self.hist[idx] = st
        self.act[idx] = 0.0
        self.act[idx, 0:2] = (hip - self.hip_stand) / HIP_SCALE
        self.ctrl_prev[idx] = [hip, hip, 0.0, 0.0]
        self.ctrl_prev2[idx] = [hip, hip, 0.0, 0.0]
        self._pos_reset(idx)

    def delayed(self):
        """State the sensors report: obs_delay (+- jitter) ms old, from the last two policy steps."""
        d = self.obs_delay
        if self.realism:
            d = d + self.rng.integers(-OBS_JITTER, OBS_JITTER + 1, self.n)
        d = np.clip(d, 0, HIST - 1)
        return self.hist[np.arange(self.n), HIST - 1 - d]

    def obs(self, s=None):
        s = s or self.measure(self.delayed())
        n = self.n
        def nz(sd, k):
            return self.rng.normal(0, sd, (n, k))
        r = self.realism
        gg, dg, nk = (self.gyro_gain[:, None], self.dhip_gain[:, None], self.noise_k[:, None]) if r else (1.0, 1.0, 1.0)
        g = s["g_b"] + self.att_bias + nz(NZ["g"], 3)
        if AUTO_TRIM:
            g = S.trim_gravity(g, self.trim)
        return np.concatenate([
            g,
            (s["w_b"] * gg + self.gyro_bias) * 0.25 + nz(NZ["w"], 3) * nk,
            (s["hip"] + self.hip_off - self.hip_stand) / HIP_SCALE + nz(NZ["hip"], 2),
            s["dhip"] * dg * 0.1 + nz(NZ["dhip"], 2) * nk,
            (s["dwhl"] + self.vf_d[:, None]) * 0.05 + nz(NZ["dwhl"], 2),
            np.c_[self.cmd[:, 0] / VX_MAX, self.cmd[:, 1] / WZ_MAX, (self.cmd[:, 2] - 0.1325) * 20.0],
            self.act] + ([self.pos_err / [S.POS_X_MAX, S.POS_YAW_MAX]] if _POS else []), axis=1).astype(np.float32)

    act_dim = 4

    def priv(self, s=None):
        """Privileged critic inputs: true body velocity / attitude / height, wheel speeds, the model variant, push
        timer."""
        s = s or self.measure(self.state)
        v_b = np.einsum("nji,nj->ni", s["R"], s["qvel"][:, 0:3])      # world -> body
        vp = self.vpar[self.var]
        return np.concatenate([
            np.c_[s["v_fwd"], v_b[:, 1], v_b[:, 2], s["wz"]], s["g_b"], s["w_b"] * 0.25,
            np.c_[(s["z"] - 0.1325) * 20.0], s["dwhl"] * 0.05,
            np.c_[(vp[:, 0] - 1) * 5, vp[:, 1] * 100, vp[:, 2] * 100, (vp[:, 3] - 0.85) * 3, (vp[:, 4] - 1) * 5,
                  (self.whl_gain[self.var] - 1) * 5, self.t_push / 7.0, self.obs_delay / 10.0, self.act_delay / 5.0,
                  self.gyro_gain - 1, self.dhip_gain - 1, (self.noise_k - 1) / 5.0]]
            + ([((self.whl_fric[self.var] - WHEEL_FRIC_0) * 100.0)[:, None]] if _V8 else [])
            + ([(self.trim * 10.0)[:, None]] if _V9 else []), 1)

    # ------------------------------------------------------------ step
    def step(self, action):
        a = np.clip(action, -1.0, 1.0)
        s0 = self.measure(self.state)
        hip_t = np.clip(self.hip_stand + HIP_SCALE * a[:, 0:2], self.hip_lo, self.hip_hi)
        w = s0["dwhl"]
        tau = TPK_W * a[:, 2:4]
        if FRIC_COMP:                                   # the runtime adds it to what the policy asks (control.py)
            self.fric_uf, comp = S.fric_step(self.fric_uf, tau.mean(1), DT)
            if FRIC_TURN:
                self.fric_m, cc = S.fric_turn(self.fric_m, comp, w, DT, S.FRIC_TAU, *FRIC_TURN)
                tau = tau + cc
            else:
                tau = tau + comp[:, None]
        tau = tau * self.whl_gain[self.var][:, None]
        if self.realism:
            tau = tau * (1.0 + self.rng.normal(0, TAU_RIPPLE, tau.shape))
        cap = np.where(tau * w > 0, TPK_W * np.clip(1.0 - np.abs(w) / W0_W, 0.0, 1.0), TPK_W)
        tau = np.clip(tau, -cap, cap)
        ctrl = np.c_[hip_t, tau]
        control = np.repeat(ctrl[:, None, :], DECIM, axis=1)
        late = np.arange(DECIM)[None, :] < self.act_delay[:, None]     # old command until the new one arrives
        control[late] = np.repeat(self.ctrl_prev[:, None, :], DECIM, axis=1)[late]
        late2 = np.arange(DECIM)[None, :] < self.act_delay[:, None] - DECIM      # delay beyond one policy step
        if late2.any():
            control[late2] = np.repeat(self.ctrl_prev2[:, None, :], DECIM, axis=1)[late2]
        self.ctrl_prev2, self.ctrl_prev = self.ctrl_prev, ctrl
        models = [self.variants[v] for v in self.var]
        st, _ = self.ro.rollout(models, self.datas, self.state, control, nstep=DECIM)
        self.state = st[:, -1, :].copy()
        self.hist = np.concatenate([self.hist[:, DECIM:], st], 1)
        bad = ~np.isfinite(self.state).all(1)
        if bad.any():
            self.state[bad] = 0.0
        s = self.measure(self.state)
        self.t += DT
        if _POS:                                         # as the robot does it: odometry from what its sensors report
            sd = self.measure(self.delayed())
            self.pos_ref, self.pos_err = S.pos_step(self.pos_ref, S.odometry(sd["whl"], sd["g_b"]) - self.odo0,
                                                    self.cmd[:, 0], self.cmd[:, 1], DT)
            if AUTO_TRIM:
                self.trim = S.trim_step(self.trim, self.pos_err[:, 0], self.cmd[:, 0], self.cmd[:, 1], DT)
            if V_FOLLOW:  # on what the sensors report (gyro with its gain and bias), once per step
                wy = sd["w_b"][:, 1] * self.gyro_gain + self.gyro_bias[:, 1]
                self.vf, sh = S.vfollow_step(self.vf, sd["dwhl"], wy, DT, V_FOLLOW)
                self.vf_d = sh[:, 0] - sd["dwhl"][:, 0]
        # ---- reward
        e_v = s["v_fwd"] - self.cmd[:, 0]
        self.v_fwd = s["v_fwd"].copy()
        e_w = s["wz"] - self.cmd[:, 1]
        e_h = s["z"] - self.cmd[:, 2]
        r = (
            1.0 * np.exp(-(e_v**2) / 0.04)
            + 1.0 * np.clip(1.0 - np.abs(e_v) / 2.5, 0.0, None)
            + 0.8 * np.exp(-(e_w**2) / 0.2)
            + 0.5 * np.clip(1.0 - np.abs(e_w) / 3.0, 0.0, None)
            + 0.6 * np.exp(-((e_h / 0.015) ** 2))
            - 2.0 * s["g_b"][:, 1] ** 2  # roll
            - 0.3 * s["g_b"][:, 0] ** 2  # pitch (needed to accelerate, so cheap)
            - 0.02 * (s["w_b"][:, 0] ** 2 + s["w_b"][:, 1] ** 2) * 0.1
            - 0.5 * (s["hip"][:, 0] - s["hip"][:, 1]) ** 2  # keep the legs together on flat ground
            - 0.05 * np.maximum(np.abs(s["wz"]) - 3.0, 0.0) ** 2  # no spinning in place
            - 1e-4 * ((s["dwhl"] - self.dwhl_prev) ** 2).sum(1)  # wheel speed jumps = chatter / slip
            - ACT_RATE * ((a - self.act) ** 2).sum(1)
            - DHIP_PEN * (s["dhip"] ** 2).sum(1)
            - 0.5 * (tau**2).sum(1) / TPK_W**2 * 0.1
        )
        if _POS:  # stay where the commands say (narrow + wide term each, as for the speeds)
            ex, ey = self.pos_err[:, 0], self.pos_err[:, 1]
            r = r + (0.8 * np.exp(-(ex / 0.05) ** 2) + 0.4 * (1.0 - np.abs(ex) / S.POS_X_MAX)
                     + 0.4 * np.exp(-(ey / 0.15) ** 2) + 0.2 * (1.0 - np.abs(ey) / S.POS_YAW_MAX))
        if STILL_W:  # standing still: no swaying, no rolling, on the spot (narrow + wide each)
            still = (np.abs(self.cmd[:, 0:2]).sum(1) == 0) & (np.abs(self.cmd_t[:, 0:2]).sum(1) == 0)
            q, wm = np.abs(s["w_b"][:, 1]), np.abs(s["dwhl"].mean(1))
            r = r + STILL_W * still * (
                0.4 * np.exp(-((q / STILL_Q) ** 2))
                + 0.3 * np.clip(1.0 - q / (10 * STILL_Q), 0.0, None)
                + 0.4 * np.exp(-((wm / STILL_WH) ** 2))
                + 0.3 * np.clip(1.0 - wm / (10 * STILL_WH), 0.0, None)
                + (0.4 * np.exp(-((self.pos_err[:, 0] / STILL_X) ** 2)) if _POS else 0.0)
            )
        fell = (s["g_b"][:, 2] > -0.6) | (s["z"] < 0.07) | bad   # tilted > ~53 deg or body down
        timeout = self.t >= self.max_t
        r = np.where(fell, -10.0, r) * DT * 10.0
        a_prev, self.act = self.act, a
        self.dwhl_prev = s["dwhl"].copy()
        # ---- commands, pushes
        self.t_cmd -= DT
        nc = np.where(self.t_cmd <= 0)[0]
        self._new_cmd(nc)
        if CMD_ACC:
            lim = np.c_[self.vx_acc, np.full(len(self.cmd), CMD_ACC[1])] * DT
            self.cmd[:, 0:2] += np.clip(self.cmd_t[:, 0:2] - self.cmd[:, 0:2], -lim, lim)
            if A_LAT:                                # fast = wide turns only
                wl = A_LAT / np.maximum(np.abs(self.cmd[:, 0]), A_LAT / WZ_MAX)
                self.cmd[:, 1] = np.clip(self.cmd[:, 1], -wl, wl)
            if H_RATE:
                self.cmd[:, 2] += np.clip(self.cmd_t[:, 2] - self.cmd[:, 2], -H_RATE * DT, H_RATE * DT)
        if self.push:
            self.t_push -= DT
            pi = np.where(self.t_push <= 0)[0]
            if len(pi):
                qv = self.state[pi, self.i_qvel:self.i_qvel + 2]
                qv += self.rng.uniform(-0.4, 0.4, (len(pi), 2))
                self.state[pi, self.i_qvel:self.i_qvel + 2] = qv
                self.t_push[pi] = self.rng.uniform(3.0, 7.0, len(pi))
        done = fell | timeout
        info = dict(
            fell=fell,
            timeout=timeout & ~fell,
            v_err=np.abs(e_v),
            w_err=np.abs(e_w),
            h_err=np.abs(e_h),
            a_step=np.abs(a - a_prev).mean(1),
            still_q=np.abs(s["w_b"][:, 1]),
            still_w=np.abs(s["dwhl"].mean(1)),
            still=(np.abs(self.cmd[:, 0:2]).sum(1) == 0),
            x_err=np.abs(self.pos_err[:, 0]),
            yaw_err=np.abs(self.pos_err[:, 1]),
        )
        term = (self.obs(), self.priv(s)) if done.any() else None
        self.reset_idx(np.where(done)[0])
        return self.obs(), r.astype(np.float32), done, info, term

    def close(self):
        if hasattr(self.ro, "close"):
            self.ro.close()
