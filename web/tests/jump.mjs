import assert from "node:assert/strict";
import { makeChick } from "./load.mjs";

const { chick: c } = await makeChick();
const steps = (n) => { for (let i = 0; i < n; ++i) c.step(); };
const gains = () => c.aHip.map(a => [c.model.actuator_gainprm[10*a], c.model.actuator_biasprm[10*a+2]]);
const normal = gains();
for (const build of ["full", "skeleton"]) {
  c.setBuild(build);
  c.reset();
  c.setPolicy("v5");
  steps(1200);
  for (let j = 0; j < 3; j++) {
    const start = c.k;
    assert.ok(c.jump.begin(), "stationary regular mode accepts J");
    assert.equal(c.mode, "v9a");
    assert.equal(c.jump.begin(), false);
    assert.equal(c.recovery.begin(true), false);
    assert.equal(c.setPolicy("v13p4"), false);
    const phases = new Set();
    let flight = 0, maxFlight = 0, gap = 0;
    for (let k = 0; k < 3300; k++) {
      c.step();
      phases.add(c.jump.phase);
      const clearance = c.jump.clearance();
      if (c.data.ncon === 0 && clearance > 0.001) {
        gap = Math.max(gap, clearance);
        maxFlight = Math.max(maxFlight, ++flight);
      } else flight = 0;
      assert.equal(c.recovery.phase, "drive");
      assert.equal(c.k, start + k + 1, "no pose resets");
    }
    assert.deepEqual([...phases], ["crouch", "push", "air", "land", "balance", "idle"]);
    assert.ok(gap > 0.025 && maxFlight * c.dt > 0.08 && c.data.ncon > 0);
    assert.ok(c.measure().tiltDeg < 15 && Math.abs(c.measure().vFwd) < 0.12);
    assert.equal(c.mode, "v5");
    assert.deepEqual(gains(), normal);
    console.log(build, "v9a jump", j+1, Math.round(gap*1000), "mm,", maxFlight, "ms clear");
  }
  assert.ok(c.jump.begin());
  steps(1150);
  assert.equal(c.jump.phase, "air");
  c.reset();
  assert.equal(c.jump.active, false);
  assert.equal(c.mode, "v5");
  assert.deepEqual(gains(), normal, "reset restores normal hip gains");
  c.cmd.wz = 0.5;
  assert.equal(c.jump.begin(), false, "no turning jumps");
  for (const [speed, release] of [[0.4, false], [-0.4, false], [0.8, false], [0.4, true]]) {
    c.reset();
    steps(1000);
    const drive = target => {
      if (c.jump.active) c.jump.goal = target;
      else c.cmd.vx += Math.max(-c.dt, Math.min(c.dt, target - c.cmd.vx));
      c.step();
    };
    for (let k = 0; k < 2500; ++k) drive(speed);
    const start = c.k, sign = Math.sign(speed);
    assert.ok(c.jump.begin());
    assert.equal(c.jump.phase, "approach");
    assert.equal(c.setPolicy("v13p4"), false);
    let x0, x1, landed = false, released = false;
    for (let k = 0; k < 4000; ++k) {
      if (release && c.jump.phase === "air") released = true;
      drive(released ? 0 : speed);
      assert.equal(c.k, start + k + 1);
      assert.equal(c.recovery.phase, "drive");
      if (c.jump.phase === "push") {
        assert.equal(c.mode, "v9a");
        assert.ok(Math.abs(c.cmd.vx) <= 0.3);
      }
      if (c.jump.phase === "air" && c.data.ncon === 0 && c.jump.clearance() > 0.001) {
        x0 ??= c.measure().x;
        x1 = c.measure().x;
      }
      if (!landed) assert.ok(sign * c.measure().vFwd > 0.05, "keeps rolling through touchdown");
      if (c.jump.phase === "land") landed = true;
    }
    assert.ok(landed && sign * (x1 - x0) > 0.025, "travel while both wheels are clear");
    assert.equal(c.jump.phase, "idle");
    assert.equal(c.mode, "v5");
    assert.deepEqual(gains(), normal);
    assert.ok(Math.abs(c.measure().vFwd - (release ? 0 : speed)) < 0.12);
    console.log(build, "rolling jump", speed, Math.round((x1-x0)*1000), "mm in air", release ? "released" : "held");
  }
  c.reset();
  c.setPolicy("v13p4");
  steps(1200);
  assert.equal(c.jump.begin(), false, "even stationary v13p4 cannot jump");
  assert.equal(c.jump.active, false);
  c.cmd.vx = 0.3;
  steps(1500);
  assert.equal(c.jump.begin(), false, "moving v13p4 cannot jump");
}
