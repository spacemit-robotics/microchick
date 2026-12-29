// Exercise both policy profiles against the same MuJoCo dynamics as the interactive page.
import assert from "node:assert/strict";
import { makeChick } from "./load.mjs";

const { chick: c } = await makeChick({ build: "full" });
const steps = (n) => { for (let j = 0; j < n; j++) c.step(); };
function recover(demo) {
  const phases = new Set();
  let contact = false, powered = false;
  const start = c.k;
  if (demo) assert.ok(c.recovery.begin(true));
  for (let i = 1; i <= 3200; i++) {
    c.step();
    assert.equal(c.k, start + i, "recovery must not reset simulation time");
    const ph = c.recovery.phase;
    if (ph !== "drive") phases.add(ph);
    if (ph === "fold" && c.recovery.touching()) contact = true;
    if (ph === "lift" && c.ctrl[c.aWhl[0]] < -0.02) powered = true;
    if (ph === "drive") c.cmd.h = Math.min(c.S.H_STAND, c.cmd.h + c.dt * 0.06);
  }
  assert.deepEqual([...phases], ["fold", "lift", "brake"]);
  assert.ok(contact && powered && !c.recovery.touching());
  assert.equal(c.recovery.phase, "drive");
  assert.ok(c.measure().tiltDeg < 15 && Math.abs(c.measure().vFwd) < 0.1);
}

for (const mode of ["v5", "v9a", "v13p4"]) {
  c.reset();
  c.setPolicy(mode);
  steps(1000);
  recover(true);
  console.log(mode, "tail contact, wheel torque and balance without reset");
}

// External disturbance, without invoking the demo.
c.setPolicy("v5");
c.reset();
steps(1200);
c.qvel[4] = -12;
recover(false);
c.reset();
steps(1000);
assert.ok(c.recovery.begin(true));
steps(700);
assert.equal(c.recovery.phase, "lift");
c.qvel[c.vWhl[0]] = c.scene.rise.W_TRIP + 1;
c.step();
assert.equal(c.recovery.phase, "down");
assert.ok(c.aWhl.every(i => c.ctrl[i] === 0));
steps(2000);
assert.equal(c.recovery.phase, "down", "failed recovery must not silently reset");

for (const build of ["full", "skeleton"]) {
  c.setBuild(build);
  c.reset();
  c.setPolicy("v13p4");
  if (build === "skeleton") {
    assert.equal(c.recovery.begin(true), false);
    assert.equal(c.model.geom_contype[c.tail], 0);
    assert.equal(c.model.geom_conaffinity[c.tail], 0);
  }
  let mean = 0;
  for (let i = 0; i < 13000; i++) {
    c.cmd.vx = Math.max(0, Math.min(4, (i - 500) * 0.0007, 4 - (i - 8000) * 0.0015));
    c.step();
    assert.equal(c.recovery.phase, "drive");
    if (i >= 7000 && i < 8000) mean += c.measure().vFwd / 1000;
  }
  console.log(build, "v13p4 mean forward speed", mean.toFixed(3), "m/s over 1 s");
  assert.equal(c.obs.length, 21);
  assert.ok(Math.abs(mean - 4) < 0.12 && Math.abs(c.measure().vFwd) < 0.15);
  assert.ok(c.measure().tiltDeg < 15);
}
