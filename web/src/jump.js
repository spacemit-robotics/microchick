// Simulation-only v9a key jump. Use wheel clearance for take-off and contact;
// MuJoCo integrates every motion, including flight and landing.
const clamp = (x, a, b) => Math.max(a, Math.min(b, x));
const approach = (x, target, delta) => x + clamp(target - x, -delta, delta);

export class Jump {
  constructor(robot) {
    this.c = robot;
    this.cfg = robot.scene.jump;
    this.phase = "idle";
    this.peak = 0;
    const a = robot.aHip[0];
    this.kp = robot.model.actuator_gainprm[10*a];
    this.kd = -robot.model.actuator_biasprm[10*a + 2];
  }

  get active() { return this.phase !== "idle"; }

  begin() {
    const c = this.c, s = c.measure();
    if (c.mode !== "v5" || this.active || c.recovery.phase !== "drive" || c.limp || c.grab ||
        c.cmd.wz || Math.abs(s.wz) > 0.35 ||
        Math.abs(s.roll) > 0.1 || s.tiltDeg > 18 || this.clearance() > 0.001) return false;
    // Keep v5 while slowing a fast approach. Hand over once inside the v9a jump envelope.
    this.goal = c.cmd.vx;
    if (Math.abs(s.vFwd) <= this.cfg.speed + this.cfg.speedMargin && Math.abs(c.cmd.vx) <= this.cfg.speed)
      c.setPolicy("v9a");
    this.start = c.k;
    this.phase = c.mode === "v5" ? "approach" : "crouch";
    this.peak = this.wait = 0;
    return true;
  }

  // The lower of the two tyre bottoms, accounting for the cylinder axis at roll.
  clearance() {
    const { wheels, data, model } = this.c;
    let h = Infinity;
    for (const g of wheels) {
      const z = Math.abs(data.geom_xmat[g*9 + 8]);
      h = Math.min(h, data.geom_xpos[g*3 + 2] - z * model.geom_size[g*3 + 1]
        - Math.sqrt(Math.max(0, 1 - z*z)) * model.geom_size[g*3]);
    }
    return h;
  }

  gains(kp, kd) {
    const m = this.c.model;
    for (const a of this.c.aHip) {
      m.actuator_gainprm[10*a] = kp;
      m.actuator_biasprm[10*a + 1] = -kp;
      m.actuator_biasprm[10*a + 2] = -kd;
    }
  }

  hip(h) {
    const a = this.cfg.hips, s = this.c.S;
    const t = clamp((h - s.H_MIN) / (s.H_MAX - s.H_MIN), 0, 1) * (a.length - 1);
    const k = Math.min(Math.floor(t), a.length - 2);
    return a[k] + (a[k+1] - a[k]) * (t-k);
  }

  finish() {
    if (!this.active) return;
    this.gains(this.kp, this.kd);
    this.phase = "idle";
    if (this.c.mode === "v9a") this.c.setPolicy("v5");
  }

  control() {
    if (!this.active) return false;
    const c = this.c, J = this.cfg, s = c.measure();
    const t = (c.k - this.start) * c.dt;
    if (c.mode === "v13p4" || c.grab || c.limp || c.recovery.phase !== "drive" || s.tiltDeg > 35) {
      this.finish();
      return false;
    }
    if (this.phase === "approach" || this.phase === "crouch" || this.phase === "balance") {
      // Read held keys again on the ground. During flight the model carries its own momentum.
      c.cmd.vx = approach(c.cmd.vx, clamp(this.goal, -J.speed, J.speed), c.dt);
    }
    if (this.phase === "approach") {
      if (t > J.timeout) { this.finish(); return false; }
      if (Math.abs(s.vFwd) > J.speed + J.speedMargin || Math.abs(c.cmd.vx) > J.speed) return false;
      this.phase = "idle";
      c.setPolicy("v9a");
      this.phase = "crouch";
    }
    if (this.phase === "crouch") {
      c.cmd.h = approach(c.cmd.h, J.low, J.downRate * c.dt);
      const steady = Math.abs(s.vFwd - c.cmd.vx) < 0.12 && Math.abs(s.wz) < 0.35 &&
        Math.abs(c.qvel[4]) < 0.6 && s.tiltDeg < 18;
      this.wait = steady && Math.abs(c.cmd.h - J.low) < 1e-6 ? this.wait + c.dt : 0;
      if (t > J.timeout) { this.finish(); return false; }
      if (this.wait < J.settle) return false;  // v9a balances through the crouch
      this.phase = "push";
      this.push = t;
      this.pitch = s.pitch;
      // Controller.push_torque: cancel speed-dependent pitch at take-off.
      const v = c.scene.position.radius * 0.5 * (c.qvel[c.vWhl[0]] + c.qvel[c.vWhl[1]]);
      this.pushTorque = clamp(v * J.torqueRate, -J.torqueMax, J.torqueMax);
      this.gains(J.pushKp, J.pushKd);
      c.cmd.h = J.high;
    }
    const gap = this.clearance();
    this.peak = Math.max(this.peak, gap);
    let torque = this.phase === "push" ? this.pushTorque : 0;
    if (this.phase === "push") {
      if (t - this.push >= J.pushMin && gap > 0.001) {
        this.phase = "air";
        this.gains(J.airKp, J.airKd);
      } else if (t - this.push > J.pushMax) {
        this.finish();
        c.recovery.stop("未能离地");
        return false;
      }
    }
    if (this.phase === "air") {
      // Track vertical speed for the tuck and extension, using wheel reaction torque to hold pitch.
      const target = c.qvel[2] > 0.35 ? J.tuck : J.land;
      c.cmd.h = approach(c.cmd.h, target, c.dt * J.legRate);
      torque = clamp(J.pitchKp * (s.pitch - this.pitch) + J.pitchKd * c.qvel[4], -J.pitchTau, J.pitchTau);
      if (gap < 0.0002 && c.qvel[2] < 0) {
        this.phase = "land";
        this.touch = t;
        this.gains(J.landKp, J.landKd);
        torque = 0;
      }
    }
    if (this.phase === "land") {
      const sunk = (s.hip[0] + s.hip[1]) / 2 > this.hip(J.land) + J.sink;
      const settled = c.qvel[c.vHip[0]] + c.qvel[c.vHip[1]] <= 0;
      if ((sunk && settled) || t - this.touch > J.squatMax) {
        this.gains(this.kp, this.kd);
        c.cmd.h = clamp(s.z, c.S.H_MIN, c.S.H_MAX);
        for (let j = 0; j < 2; j++) c.ctrl[c.aHip[j]] = s.hip[j];
        c.resumePolicy();
        this.phase = "balance";
      }
    }
    if (this.phase === "balance") {
      c.cmd.h = approach(c.cmd.h, c.S.H_STAND, c.dt * J.riseRate);
      if (t - this.push >= J.hold) this.finish();
      return false;
    }
    if (t - this.push > J.hold) {
      this.finish();
      c.recovery.stop("未能落地");
      return false;
    }
    const hip = this.hip(c.cmd.h);
    for (let j = 0; j < 2; j++) {
      c.ctrl[c.aHip[j]] = hip;
      const spin = c.qvel[c.vWhl[j]];
      c.ctrl[c.aWhl[j]] = Math.abs(spin) >= J.maxSpin && spin * torque > 0 ? 0 : torque;
    }
    return true;
  }
}
