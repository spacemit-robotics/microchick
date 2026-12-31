"""MuJoCo robot behind the fake hardware of src/microchick/simulation/fakehw.py, on a virtual clock: the real controller
(src/microchick/control/controller.py) talks bytes to it exactly as to the DM-USB2CAN and the DM-IMU-L1.

Model = the training model (microchick.simulation.env.training_xml: meshes stripped, build variant from
drop_skeleton.json) with
the hip servos turned back into torque motors: the hip PD runs inside the fake motor from the MIT commands, every
physics step (default 0.5 ms, the CAD model's own step; training used 1 ms with MuJoCo's position actuator).
A "hand" (spring-damper on the body pose) holds the robot upright until release(); kick() adds a body velocity
like the training pushes."""
import math
import os
import re

import mujoco
import numpy as np



from microchick.control import config as C
from microchick.simulation import fakehw
from microchick.policy import spec
from microchick.simulation.env import ChickEnv, shell_visuals, training_xml


from microchick.paths import ROOT
MJCF = os.path.join(ROOT, "resources/mjcf/chick.xml")


def sim_xml(dt, visual=False):
    """visual: the full CAD model with its meshes (they are mass-free, non-colliding group 1 geoms, so the physics is
    the same; only for the viewer)."""
    if visual:
        x = open(MJCF).read()
        mesh_dir = os.path.normpath(os.path.join(os.path.dirname(MJCF), "../meshes"))
        x, n = re.subn(r'meshdir="[^"]*"', 'meshdir="%s"' % mesh_dir, x)
        assert n == 1
        assert x.count('<motor name="hip_') == 2, "hip actuators are not torque motors in chick.xml"
    else:
        x = training_xml()
        x, n = re.subn(r'<position name="(hip_[lr])" joint="(hip_[lr])"[^>]*/>',
                       r'<motor name="\1" joint="\2" ctrlrange="-%g %g"/>' % (spec.HIP_FORCE, spec.HIP_FORCE), x)
        assert n == 2, "hip actuators not found"
    x, n = re.subn(r'timestep="[0-9.e-]+"', 'timestep="%g"' % dt, x)
    assert n == 1
    return x


class Sim:
    def __init__(self, build="skeleton", truth=None, dt=0.0005, d_cmd=0.002, d_fb=0.001, d_imu=0.0015, jitter=0.0,
                 seed=0, hip0=spec.HIP_STAND, gyro_bias=(0, 0, 0), visual=False, lag=None):
        """truth: hidden mounting of the hardware = what state/calib.json should say
        (motors: {name: {sign, offset}}, imu: {R_mount, quat_conj})."""
        self.clock = fakehw.VClock()
        self.rng = np.random.default_rng(seed)
        env = ChickEnv(n_envs=1, n_threads=1, n_variants=1, randomize=False, push=False, xml=sim_xml(dt, visual),
                       build=build)
        self.m = env.variants[0]
        self.d = mujoco.MjData(self.m)
        env.close()
        m = self.m
        if visual and build == "skeleton":
            for name in shell_visuals(m):
                m.geom_rgba[m.geom(name).id, 3] = 0.0
        self.dt = m.opt.timestep
        self.jq = {n: m.jnt_qposadr[m.joint(n).id] for n in ("hip_l", "hip_r", "wheel_l", "wheel_r")}
        self.jv = {n: m.jnt_dofadr[m.joint(n).id] for n in ("hip_l", "hip_r", "wheel_l", "wheel_r")}
        self.act = {n: m.actuator(n).id for n in ("hip_l", "hip_r", "wheel_l", "wheel_r")}
        self.base = m.body("base_link").id
        self.site = m.site("imu").id
        self.base_mass = float(m.body_mass[self.base])
        k = int(np.argmin([abs(h - hip0) for h, _ in env.table]))
        self.start_state, self.state_spec = env.table[k][1].copy(), env.spec
        mujoco.mj_setState(m, self.d, self.start_state, self.state_spec)
        self.d.ctrl[:] = 0
        self.d.time = 0.0
        mujoco.mj_forward(m, self.d)
        truth = truth or {}
        tm, ti = truth.get("motors", {}), truth.get("imu", {})
        motors = []
        for name, sid, mid in C.MOTORS:
            t = tm.get(name, {})
            motors.append(fakehw.FakeMotor(name, sid, mid, "hip" if name.startswith("hip") else "wheel",
                                           sign=t.get("sign", 1), offset=t.get("offset", 0.0)))
            if lag:                # dict(wheel_tau=, hip_tau=, hip_vel=) in s: inner-loop lag of the drives (fakehw)
                kind = motors[-1].kind
                motors[-1].tau_lp = lag.get(kind + "_tau", 0.0)
                motors[-1].vel_lp = lag.get(kind + "_vel", 0.0)
        self.bus = fakehw.FakeCanBus(motors, self, self.clock, d_cmd=d_cmd, d_fb=d_fb, jitter=jitter, rng=self.rng)
        self.imu = fakehw.SimImu(self, self.clock, R_mount=ti.get("R_mount"), quat_conj=ti.get("quat_conj", False),
                                 delay=d_imu, gyro_bias=gyro_bias)
        self.hand = True
        self.hand_pos, self.hand_quat = self.d.qpos[0:3].copy(), self.d.qpos[3:7].copy()
        self.v_prev, self.a_w = self._site_vel(), np.zeros(3)
        self.n_steps = 0
        self.ext = None                    # extra xfrc_applied (nbody x 6) every step, e.g. a mouse push in the viewer

    # ------------------------------------------------------------ world interface for fakehw
    def joint(self, name):
        return float(self.d.qpos[self.jq[name]]), float(self.d.qvel[self.jv[name]])

    def body(self):
        R = self.d.xmat[self.base].reshape(3, 3).copy()
        return R, self.d.qvel[3:6].copy(), self.a_w

    def _site_vel(self):
        r = np.zeros(6)
        mujoco.mj_objectVelocity(self.m, self.d, mujoco.mjtObj.mjOBJ_SITE, self.site, r, 0)
        return r[3:6].copy()

    # ------------------------------------------------------------ control of the experiment
    def release(self):
        self.hand = False
        self.d.xfrc_applied[self.base] = 0

    def reset_pose(self):
        """Back to the start pose (upright, held by the hand) at the current time; motors keep their state."""
        t = self.d.time
        mujoco.mj_setState(self.m, self.d, self.start_state, self.state_spec)
        self.d.time = t
        self.d.qvel[:] = 0
        self.d.xfrc_applied[:] = 0
        self.hand = True
        self.hand_pos, self.hand_quat = self.d.qpos[0:3].copy(), self.d.qpos[3:7].copy()
        mujoco.mj_forward(self.m, self.d)
        self.v_prev = self._site_vel()

    def kick(self, dv):
        """Add a world-frame velocity (m/s, x / y) to the body, like the training pushes."""
        self.d.qvel[0:len(dv)] += dv

    def tilt_deg(self):
        R = self.d.xmat[self.base].reshape(3, 3)
        return math.degrees(math.acos(max(-1.0, min(1.0, R[2, 2]))))

    def height(self):
        return float(self.d.qpos[2])

    def v_fwd(self):
        R = self.d.xmat[self.base].reshape(3, 3)
        fx = np.array([R[0, 0], R[1, 0], 0.0])
        fx /= np.linalg.norm(fx) + 1e-9
        return float(self.d.qvel[0:3] @ fx)

    def wz(self):
        R = self.d.xmat[self.base].reshape(3, 3)
        return float((R @ self.d.qvel[3:6])[2])

    def _hand_force(self):
        d = self.d
        e = self.hand_pos - d.qpos[0:3]
        f = 3000.0 * e - 60.0 * d.qvel[0:3]
        f[2] = 0.0                                  # the legs carry the weight; the hand keeps it upright and in place
        qe = np.zeros(3)
        mujoco.mju_subQuat(qe, self.hand_quat, d.qpos[3:7])       # body-frame rotation vector to the held pose
        R = d.xmat[self.base].reshape(3, 3)
        tq = R @ (20.0 * qe - 0.8 * d.qvel[3:6])
        d.xfrc_applied[self.base, 0:3] = f
        d.xfrc_applied[self.base, 3:6] = tq

    # ------------------------------------------------------------ time
    def advance_to(self, t):
        d = self.d
        while d.time + self.dt <= t + 1e-9:
            self.clock.t = d.time
            self.imu.emit_due(d.time)
            tau = self.bus.torques(d.time)
            for name, a in self.act.items():
                d.ctrl[a] = tau[name]
            d.xfrc_applied[:] = 0
            if self.hand:
                self._hand_force()
            if self.ext is not None:
                d.xfrc_applied += self.ext
            mujoco.mj_step(self.m, d)
            v = self._site_vel()
            self.a_w = (v - self.v_prev) / self.dt
            self.v_prev = v
            self.n_steps += 1
        self.clock.t = max(self.clock.t, t)

    sleep_until = advance_to
