// Microchick simulation core, shared by the browser game (main.js) and the Node tests (tests/*.mjs).
// One robot in the training environment of microchick.simulation.env (ChickEnv.step): 1 ms physics, policy every 10 ms,
// hip position servos, wheel torque capped by the H3510 torque-speed line - without the training noise, and with
// fixed delays (sensor age obsDelay ms, command latency actDelay ms; training drew 2-14 / 1-6 ms).
// No DOM here.

import { Jump } from "./jump.js";
import { Recovery } from "./recovery.js";

export function b64f32(s) {
  const bin = atob(s);
  const u8 = new Uint8Array(bin.length);
  for (let i = 0; i < bin.length; i++) u8[i] = bin.charCodeAt(i);
  return new Float32Array(u8.buffer);
}

// Actor MLP of microchick.policy.spec NpPolicy: running-norm clip 5, ELU hidden layers, linear output.
export class Policy {
  constructor(p) {
    this.mean = b64f32(p.obs_mean);
    const v = b64f32(p.obs_var);
    this.std = Float64Array.from(v, (x) => Math.sqrt(x + 1e-8));
    this.layers = p.layers.map((l) => ({ rows: l.rows, cols: l.cols, W: b64f32(l.W), b: b64f32(l.b),
                                        out: new Float64Array(l.rows) }));
    this.x = new Float64Array(this.mean.length);
  }
  run(obs) {
    const x = this.x;
    for (let i = 0; i < x.length; i++) x[i] = Math.min(5, Math.max(-5, (obs[i] - this.mean[i]) / this.std[i]));
    let inp = x;
    const L = this.layers;
    for (let j = 0; j < L.length; j++) {
      const { rows, cols, W, b, out } = L[j];
      for (let r = 0; r < rows; r++) {
        let s = b[r];
        const o = r * cols;
        for (let c = 0; c < cols; c++) s += W[o + c] * inp[c];
        out[r] = j < L.length - 1 ? (s > 0 ? s : Math.expm1(s)) : s;
      }
      inp = out;
    }
    return inp;
  }
}

const clip = (x, lo, hi) => Math.min(hi, Math.max(lo, x));

export class Chick {
  // mujoco: the loaded @mujoco/mujoco module; scene: assets/scene.json; xml: assets/chick.xml text;
  // meshes: Map file name -> Uint8Array
  constructor(mujoco, scene, xml, meshes, { build = "skeleton", obsDelay = 6, actDelay = 3 } = {}) {
    this.mj = mujoco;
    this.S = scene.spec;
    this.scene = scene;
    const vfs = new mujoco.MjVFS();
    for (const [name, bytes] of meshes) vfs.addBuffer(name, bytes);
    this.model = mujoco.MjModel.from_xml_string(xml, vfs);
    vfs.delete();
    this.data = new mujoco.MjData(this.model);
    const m = this.model, id = (t, n) => {
      const i = mujoco.mj_name2id(m, t, n);
      if (i < 0) throw new Error("missing " + n);
      return i;
    };
    const J = mujoco.mjtObj.mjOBJ_JOINT.value;
    this.base = id(mujoco.mjtObj.mjOBJ_BODY.value, "base_link");
    const jq = (n) => m.jnt_qposadr[id(J, n)], jv = (n) => m.jnt_dofadr[id(J, n)];
    this.wheels = ["c_wheel_l", "c_wheel_r"].map(n => id(mujoco.mjtObj.mjOBJ_GEOM.value, n));
    this.tail = id(mujoco.mjtObj.mjOBJ_GEOM.value, "c_tail");
    this.qWhl = [jq("wheel_l"), jq("wheel_r")];
    this.qHip = [jq("hip_l"), jq("hip_r")];
    this.vHip = [jv("hip_l"), jv("hip_r")];
    this.vWhl = [jv("wheel_l"), jv("wheel_r")];
    this.aHip = [id(mujoco.mjtObj.mjOBJ_ACTUATOR.value, "hip_l"), id(mujoco.mjtObj.mjOBJ_ACTUATOR.value, "hip_r")];
    this.aWhl = [id(mujoco.mjtObj.mjOBJ_ACTUATOR.value, "wheel_l"), id(mujoco.mjtObj.mjOBJ_ACTUATOR.value, "wheel_r")];
    this.dt = m.opt.timestep;
    if (Math.abs(this.dt - this.S.DT_PHYS) > 1e-12) throw new Error("timestep " + this.dt);
    this.policies = { v5: new Policy(scene.policy), v9a: new Policy(scene.normal), v13p4: new Policy(scene.fast) };
    this.mode = "v5";
    this.obsDelay = obsDelay;
    this.actDelay = actDelay;
    this.cmd = { vx: 0, wz: 0, h: this.S.H_STAND };
    this.act = new Float64Array(4);
    this.ctrlOld = new Float64Array(4);
    this.ctrlNew = new Float64Array(4);
    this.NH = 2 * this.S.DECIM;                       // sensor history: last 20 physics steps (as the env)
    this.hist = Array.from({ length: this.NH }, () => new Float64Array(15));
    this.hi = 0;                                      // index of the newest entry
    this.grab = null;                                 // mouse pull: {body, local[3], target[3], prev[3]|null}
    this.limp = false;                                // motors off (fallen)
    this.views();
    this.jump = new Jump(this);
    this.setBuild(build);
    this.reset();
  }

  views() {
    const d = this.data;
    this.qpos = d.qpos; this.qvel = d.qvel; this.ctrl = d.ctrl; this.xfrc = d.xfrc_applied;
    this.xpos = d.xpos; this.xmat = d.xmat; this.xipos = d.xipos;
  }

  // WASM memory growth detaches typed-array views; re-take them when that happened
  checkViews() {
    if (this.qpos.length === 0) this.views();
  }

  // base_link mass / COM / inertia of a build, written into the compiled model like ChickEnv._set_base
  setBuild(name) {
    const b = this.scene.builds[name];
    if (!b) throw new Error("build " + name);
    const m = this.model, i = this.base;
    m.geom_contype[this.tail] = name === "full" ? 2 : 0;
    m.geom_conaffinity[this.tail] = name === "full" ? 1 : 0;
    m.body_mass[i] = b.mass;
    for (let k = 0; k < 3; k++) { m.body_ipos[3 * i + k] = b.ipos[k]; m.body_inertia[3 * i + k] = b.inertia[k]; }
    for (let k = 0; k < 4; k++) m.body_iquat[4 * i + k] = b.iquat[k];
    // Recompute inverse weights and subtree masses, as in ChickEnv.
    this.mj.mj_setConst(m, this.data);
    this.build = name;
    this.checkViews();
    let M = 0;
    for (let k = 1; k < m.nbody; k++) M += m.body_mass[k];
    this.mass = M;
  }

  // Balanced start pose (table entry nearest the stand hip angle), at (x, y) facing yaw; zero velocity.
  reset(x = 0, y = 0, yaw = 0) {
    const mj = this.mj, m = this.model, d = this.data, S = this.S;
    let best = this.scene.table[0];
    for (const e of this.scene.table) if (Math.abs(e.hip - S.HIP_STAND) < Math.abs(best.hip - S.HIP_STAND)) best = e;
    this.jump.finish();
    this.jump.peak = 0;
    mj.mj_resetData(m, d);
    this.views();
    const q = this.qpos, c = Math.cos(yaw), s = Math.sin(yaw);
    for (let k = 0; k < m.nq; k++) q[k] = best.qpos[k];
    for (let k = 0; k < m.nv; k++) this.qvel[k] = best.qvel[k];
    const px = best.qpos[0], py = best.qpos[1];
    q[0] = x + c * px - s * py;
    q[1] = y + s * px + c * py;
    const qz = [Math.cos(yaw / 2), 0, 0, Math.sin(yaw / 2)], q0 = best.qpos.slice(3, 7);
    q[3] = qz[0] * q0[0] - qz[3] * q0[3];
    q[4] = qz[0] * q0[1] - qz[3] * q0[2];
    q[5] = qz[0] * q0[2] + qz[3] * q0[1];
    q[6] = qz[0] * q0[3] + qz[3] * q0[0];
    this.act.fill(0);
    this.act[0] = this.act[1] = (best.hip - S.HIP_STAND) / S.HIP_SCALE;
    this.ctrlNew.set([best.hip, best.hip, 0, 0]);
    this.ctrlOld.set(this.ctrlNew);
    for (let k = 0; k < 4; k++) this.ctrl[k] = 0;
    this.ctrl[this.aHip[0]] = this.ctrl[this.aHip[1]] = best.hip;
    mj.mj_forward(m, d);
    Object.assign(this.cmd, { vx: 0, wz: 0, h: S.H_STAND });
    this.k = 0;
    this.t = 0;
    this.limp = false;
    this.grab = null;
    this.xfrc.fill(0);
    for (let j = 0; j < this.NH; j++) this.record(j);
    this.hi = this.NH - 1;
    this.setPolicy(this.mode);
    this.recovery = new Recovery(this);
  }

  resumePolicy() {
    this.refX = this.refYaw = null;
    for (let i = 0; i < 2; i++) {
      const hip = this.ctrl[this.aHip[i]], torque = this.ctrl[this.aWhl[i]];
      this.ctrlNew[i] = hip;
      this.ctrlNew[i + 2] = torque;
      this.act[i] = (hip - this.S.HIP_STAND) / this.S.HIP_SCALE;
      this.act[i + 2] = torque / this.S.TPK_W;
    }
    this.ctrlOld.set(this.ctrlNew);
  }

  // Reset only the policy reference on a mode change. Never teleport the robot.
  setPolicy(mode) {
    if (this.jump.active) return false;
    const policy = this.policies[mode];
    if (!policy || policy.mean.length !== (mode === "v5" ? 19 : 21))
      throw new Error("Invalid policy: " + mode);
    this.mode = mode;
    this.policy = policy;
    this.obs = new Float64Array(policy.mean.length);
    this.refX = this.refYaw = null;
  }

  // sensor history entry: quat(4) w_b(3) hip(2) dhip(2) dwhl(2) whl(2)
  record(j) {
    const h = this.hist[j], q = this.qpos, v = this.qvel;
    h[0] = q[3]; h[1] = q[4]; h[2] = q[5]; h[3] = q[6];
    h[4] = v[3]; h[5] = v[4]; h[6] = v[5];
    h[7] = q[this.qHip[0]]; h[8] = q[this.qHip[1]];
    h[9] = v[this.vHip[0]]; h[10] = v[this.vHip[1]];
    h[13] = q[this.qWhl[0]]; h[14] = q[this.qWhl[1]];
    h[11] = v[this.vWhl[0]]; h[12] = v[this.vWhl[1]];
  }

  buildObs() {
    const S = this.S, o = this.obs;
    const h = this.hist[(this.hi - Math.min(this.obsDelay, this.NH - 1) + this.NH) % this.NH];
    const w = h[0], x = h[1], y = h[2], z = h[3];
    o[0] = -2 * (x * z - w * y);
    o[1] = -2 * (y * z + w * x);
    o[2] = -(1 - 2 * (x * x + y * y));
    o[3] = h[4] * 0.25; o[4] = h[5] * 0.25; o[5] = h[6] * 0.25;
    o[6] = (h[7] - S.HIP_STAND) / S.HIP_SCALE; o[7] = (h[8] - S.HIP_STAND) / S.HIP_SCALE;
    o[8] = h[9] * 0.1; o[9] = h[10] * 0.1;
    o[10] = h[11] * 0.05; o[11] = h[12] * 0.05;
    o[12] = this.cmd.vx / S.VX_MAX;
    o[13] = this.cmd.wz / S.WZ_MAX;
    o[14] = (this.cmd.h - S.H_STAND) * 20.0;
    for (let k = 0; k < 4; k++) o[15 + k] = this.act[k];
    if (o.length === 21) {
      // spec.odometry_1 and pos_step_1. Keep the training scale (0.8) for vx.
      const { radius, track, xMax, yawMax } = this.scene.position;
      const dx = radius * (0.5 * (h[13] + h[14]) + Math.atan2(o[0], -o[2]));
      const yaw = radius * (h[14] - h[13]) / track;
      const dt = this.dt * S.DECIM;
      const ex = clip((this.refX ?? dx) + this.cmd.vx * dt - dx, -xMax, xMax);
      const ey = clip((this.refYaw ?? yaw) + this.cmd.wz * dt - yaw, -yawMax, yawMax);
      this.refX = dx + ex;
      this.refYaw = yaw + ey;
      o[19] = ex / xMax;
      o[20] = ey / yawMax;
    }
    return o;
  }

  policyStep() {
    const S = this.S;
    const out = this.policy.run(this.buildObs());
    const a = this.act;
    for (let k = 0; k < 4; k++) a[k] = clip(out[k], -1, 1);
    this.ctrlOld.set(this.ctrlNew);
    const n = this.ctrlNew;
    for (let s = 0; s < 2; s++) {
      n[s] = clip(S.HIP_STAND + S.HIP_SCALE * a[s], S.HIP_LO, S.HIP_HI);
      const w = this.qvel[this.vWhl[s]];
      const tau = S.TPK_W * a[2 + s];
      const cap = tau * w > 0 ? S.TPK_W * clip(1 - Math.abs(w) / S.W0_W, 0, 1) : S.TPK_W;
      n[2 + s] = clip(tau, -cap, cap);
    }
  }

  // one physics step (policy first on every 10th)
  step() {
    if (!this.jump.control() && !this.recovery.control()) this.drive();
    this.applyGrab();
    this.mj.mj_step(this.model, this.data);
    this.k++;
    this.t += this.dt;
    this.hi = (this.hi + 1) % this.NH;
    this.record(this.hi);
  }

  drive() {
    const D = this.S.DECIM, sub = this.k % D;
    if (sub === 0 && !this.limp) this.policyStep();
    const c = sub < this.actDelay ? this.ctrlOld : this.ctrlNew, ctrl = this.ctrl;
    if (this.limp) {                                  // motors off: hips held where they are (servo damping), wheels free
      ctrl[this.aHip[0]] = this.qpos[this.qHip[0]]; ctrl[this.aHip[1]] = this.qpos[this.qHip[1]];
      ctrl[this.aWhl[0]] = ctrl[this.aWhl[1]] = 0;
    } else {
      ctrl[this.aHip[0]] = c[0]; ctrl[this.aHip[1]] = c[1]; ctrl[this.aWhl[0]] = c[2]; ctrl[this.aWhl[1]] = c[3];
    }
  }

  // Mouse pull: spring-damper from the grabbed point to the target, applied at that point, every physics step.
  applyGrab() {
    const g = this.grab, f = this.xfrc;
    if (!g) { if (this.grabWas) { f.fill(0); this.grabWas = false; } return; }
    this.grabWas = true;
    f.fill(0);
    const b = g.body, R = this.xmat, P = this.xpos, l = g.local, p = g.point, v = g.vel;
    let F0 = 0, F1 = 0, F2 = 0;
    for (let r = 0; r < 3; r++) {
      const x = P[3 * b + r] + R[9 * b + 3 * r] * l[0] + R[9 * b + 3 * r + 1] * l[1] + R[9 * b + 3 * r + 2] * l[2];
      v[r] = g.fresh ? 0 : (x - p[r]) / this.dt;
      p[r] = x;
    }
    g.fresh = false;
    const K = 60, C = 2 * Math.sqrt(K) * 0.6, M = this.mass, T = g.target;
    F0 = M * (K * (T[0] - p[0]) - C * v[0]);
    F1 = M * (K * (T[1] - p[1]) - C * v[1]);
    F2 = M * (K * (T[2] - p[2]) - C * v[2]);
    const n = Math.hypot(F0, F1, F2), Fmax = 1.6 * M * 9.81;
    if (n > Fmax) { F0 *= Fmax / n; F1 *= Fmax / n; F2 *= Fmax / n; }
    const r0 = p[0] - this.xipos[3 * b], r1 = p[1] - this.xipos[3 * b + 1], r2 = p[2] - this.xipos[3 * b + 2];
    f[6 * b] = F0; f[6 * b + 1] = F1; f[6 * b + 2] = F2;
    f[6 * b + 3] = r1 * F2 - r2 * F1;
    f[6 * b + 4] = r2 * F0 - r0 * F2;
    f[6 * b + 5] = r0 * F1 - r1 * F0;
  }

  // grab body b at world point p (world -> body-local)
  startGrab(b, p) {
    const R = this.xmat, P = this.xpos, d = [p[0] - P[3 * b], p[1] - P[3 * b + 1], p[2] - P[3 * b + 2]];
    const local = [0, 1, 2].map((c) => R[9 * b + c] * d[0] + R[9 * b + 3 + c] * d[1] + R[9 * b + 6 + c] * d[2]);
    this.grab = { body: b, local, target: p.slice(), point: p.slice(), vel: [0, 0, 0], fresh: true };
  }

  push(dvx, dvy) {                                   // like the training pushes: base velocity change
    this.qvel[0] += dvx;
    this.qvel[1] += dvy;
  }

  // what the env's measure() reports, for the HUD and the tests
  measure() {
    const q = this.qpos, v = this.qvel, w = q[3], x = q[4], y = q[5], z = q[6];
    const R00 = 1 - 2 * (y * y + z * z), R10 = 2 * (x * y + w * z);
    const R20 = 2 * (x * z - w * y), R21 = 2 * (y * z + w * x), R22 = 1 - 2 * (x * x + y * y);
    const nf = Math.hypot(R00, R10) + 1e-9;
    return {
      x: q[0], y: q[1], z: q[2], yaw: Math.atan2(R10, R00),
      vFwd: (v[0] * R00 + v[1] * R10) / nf,
      wz: R20 * v[3] + R21 * v[4] + R22 * v[5],
      pitch: Math.atan2(-R20, R22), roll: Math.asin(clip(R21, -1, 1)),
      gz: -R22,                                        // g_b[2]; training "fell" = gz > -0.6 or z < 0.07
      tiltDeg: (Math.acos(clip(R22, -1, 1)) * 180) / Math.PI,
      hip: [q[this.qHip[0]], q[this.qHip[1]]],
    };
  }
}
