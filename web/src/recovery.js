// Rear support and wheel-driven recovery. All transitions use simulation time.
// The pose is read from MuJoCo. Only the two hip targets and wheel torques are written.
const rad = Math.PI / 180;
const clamp = (x, a, b) => Math.max(a, Math.min(b, x));

export class Recovery {
  constructor(chick) {
    this.robot = chick;
    this.C = chick.scene.rise;
    this.period = Math.round(1 / (this.C.HZ * chick.dt));
    this.phase = "drive";
    this.contactTime = 0;
    this.fallTime = 0;
  }

  // Distance to the lower edge of the transverse roller, including body roll.
  touching() {
    const c = this.robot, g = c.tail, d = c.data, size = c.model.geom_size;
    return c.build === "full" && d.geom_xpos[3*g + 2] - size[3*g]
      - Math.abs(d.geom_xmat[9*g + 8]) * size[3*g + 1] < 0.0005;
  }

  begin(demo) {
    const c = this.robot, s = c.measure();
    if (c.jump.active || c.build !== "full" || this.phase !== "drive" || c.grab) return false;
    if (demo && (s.tiltDeg > 20 || Math.abs(s.vFwd) > 0.15 || Math.abs(s.wz) > 0.4)) return false;
    this.phase = "fold";
    this.start = c.k;
    this.hip = s.hip;
    this.demo = demo;
    this.quiet = 0;
    this.reason = "";
    c.cmd.vx = c.cmd.wz = 0;
    c.cmd.h = c.S.H_MIN;
    return true;
  }

  stop(reason) {
    this.phase = "down";
    this.reason = reason;
    this.robot.limp = true;
    this.robot.cmd.vx = this.robot.cmd.wz = 0;
  }

  control() {
    const c = this.robot, C = this.C, dt = this.period * c.dt;
    if (c.k % this.period === 0 && this.phase === "drive") {
      const s = c.measure();
      const rear = this.touching() && s.pitch < C.PITCH_HI * rad && Math.abs(s.roll) < C.ROLL_MAX * rad;
      this.contactTime = !c.grab && rear ? this.contactTime + dt : 0;
      this.fallTime = !c.grab && (s.gz > -0.6 || s.z < 0.07) ? this.fallTime + dt : 0;
      if (this.contactTime >= 0.08) this.begin(false);
      else if (this.fallTime >= 0.15) this.stop("已倒地");
    }
    if (this.phase === "drive" || this.phase === "down") return false;
    if (c.grab) { this.stop("起身中断"); return false; }
    if ((c.k - this.start) % this.period) return true;
    const t = (c.k - this.start) * c.dt, s = c.measure();
    const th = s.pitch, w = c.qvel[4], wz = c.qvel[5];
    const left = c.qvel[c.vWhl[0]], right = c.qvel[c.vWhl[1]];
    const v = c.scene.position.radius * ((left + right) / 2 + w);
    const bal = C.BAL_DEG * rad;
    const vc = v + C.L * w * Math.cos(th - bal);
    const wheelSpeed = Math.max(Math.abs(left), Math.abs(right));
    if (Math.abs(s.roll) > C.ROLL_MAX * rad || th < C.PITCH_LO * rad ||
        (this.phase !== "fold" && wheelSpeed > C.W_TRIP)) {
      this.stop("姿态或轮速超出起身范围");
      return false;
    }

    if (this.phase === "fold") {
      const f = clamp(t / C.HIP_S, 0, 1);
      // A short forward wheel drive lets the body tip backwards under gravity.
      if (th < -5 * rad || t >= 0.13 || wheelSpeed > C.W_TRIP) this.demo = false;
      for (let j = 0; j < 2; j++) {
        c.ctrl[c.aHip[j]] = this.hip[j] + (c.S.HIP_HI - this.hip[j]) * f * f * (3 - 2*f);
        c.ctrl[c.aWhl[j]] = this.demo ? 0.06 : 0;
      }
      // After a disturbance, let unloaded wheels coast. Never start the lift while spinning.
      const ready = wheelSpeed < 5 && this.touching() && th <= C.PITCH_HI * rad && Math.min(...s.hip) >= C.HIP_MIN
        && Math.max(Math.abs(c.qvel[3]), Math.abs(w), Math.abs(wz)) < C.GYRO_MAX * rad;
      this.quiet = ready ? this.quiet + dt : 0;
      if (t > C.MAX_S) this.stop("未能稳定落在尾部");
      else if (this.quiet > 0.3 && f === 1) {
        this.phase = "lift";
        this.go = t;
        this.th0 = th;
        this.up = false;
        this.floor = clamp(C.TAU_HOLD * Math.tan(Math.max(bal - th, 0)), C.TAU_MIN, C.TAU0);
        this.budget = this.floor;
        this.cap = C.TAU_MAX;
        this.speed = vc;
        this.last = this.spins = this.sync = 0;
        this.low = false;
      }
      return true;
    }

    // 200 Hz lift, braking and traction limit from Controller.rise_step.
    if (th > this.th0 + rad*C.LIFT_DEG) this.up = true;
    if ((!this.up && t - this.go >= C.LIFT_S) || th < this.th0 - rad*C.BACK_DEG || t - this.go > C.MAX_S) {
      this.stop("起身失败");
      return false;
    }
    if (this.phase === "lift" && th >= bal - rad*C.NEAR_DEG) {
      this.phase = "brake";
      this.brake = t;
    }
    let u = C.KP * (th - bal + C.TD * w);
    if (this.phase === "brake") {
      const x = Math.min(1, (t - this.brake) / C.KV_S);
      u = C.KP * (th - bal) + C.KD2 * w + x * C.KV * clamp(v, -C.VCLIP, C.VCLIP);
      if (x === 1 && t - this.go >= C.HIP_S && Math.abs(th - bal) < rad*C.HAND_DEG &&
          Math.abs(w) < rad*C.HAND_RATE && Math.max(Math.abs(v), Math.abs(this.speed)) < C.HAND_V && !this.low) {
        c.resumePolicy();
        this.phase = "drive";
        this.contactTime = this.fallTime = 0;
        return false;
      }
    }
    if (u * this.last < 0) this.sync = t + C.SYNC_S;
    if (t < this.sync) {
      this.speed = vc;
      this.low = false;
      this.budget = Math.max(this.budget, this.cap);
    } else this.speed += clamp(vc - this.speed, -C.A_MAX*dt, C.A_MAX*dt);
    const slip = (vc - this.speed) * (this.last > 0 ? 1 : -1);
    this.spins = slip > C.SLIP ? this.spins + 1 : 0;
    if (!this.low && this.spins >= 2) {
      this.cap = Math.max(C.SPIN_CUT * Math.abs(this.last), this.floor);
      this.low = true;
      this.hold = t + C.SPIN_HOLD;
    } else if (this.low && (slip < C.SLIP/2 || t >= this.hold)) {
      this.low = false;
      this.budget = this.cap;
    } else if (!this.low) {
      this.cap = Math.min(this.cap + C.CAP_UP * dt, C.TAU_MAX);
      this.budget = Math.min(this.budget + C.TAU_UP * dt, this.cap);
    }
    if (this.low) this.budget = C.TAU_MIN;
    this.last = clamp(u, -this.budget, this.budget);
    const diff = clamp(-C.KYAW * wz, -C.DMAX, C.DMAX);
    c.ctrl[c.aWhl[0]] = this.last - diff;
    c.ctrl[c.aWhl[1]] = this.last + diff;
    return true;
  }
}
