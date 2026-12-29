// Parity with the training env: replay the reference commands, compare obs / action / qpos per policy step.
// node web/tests/parity.mjs build/web-tests/ref-skeleton.json
import fs from "node:fs";
import { makeChick } from "./load.mjs";

const ref = JSON.parse(fs.readFileSync(process.argv[2], "utf8"));
const { chick } = await makeChick({ build: ref.build, obsDelay: ref.obs_delay, actDelay: ref.act_delay });
const D = chick.S.DECIM;
const err = { obs: [], act: [], qpos: [] };
const maxAbs = (a, b) => a.reduce((m, x, i) => Math.max(m, Math.abs(x - b[i])), 0);
ref.rows.forEach((r, i) => {
  chick.cmd = { vx: r.cmd[0], wz: r.cmd[1], h: r.cmd[2] };
  chick.step();
  err.obs.push(maxAbs(Array.from(chick.obs), r.obs));
  err.act.push(maxAbs(Array.from(chick.act), r.act));
  for (let j = 1; j < D; j++) chick.step();
  err.qpos.push(maxAbs(Array.from(chick.qpos), r.qpos));
});
const at = (a, n) => Math.max(...a.slice(0, n));
for (const n of [1, 10, 50, 100, 200, ref.rows.length])
  console.log(`first ${String(n).padStart(3)} policy steps: max |obs| ${at(err.obs, n).toExponential(2)}  |act| ${at(err.act, n).toExponential(2)}  |qpos| ${at(err.qpos, n).toExponential(2)}`);
const s = chick.measure();
const last = ref.rows[ref.rows.length - 1].qpos;
console.log(`end (ref mujoco ${ref.mujoco}, ${ref.build}): js x ${s.x.toFixed(3)} y ${s.y.toFixed(3)} z ${s.z.toFixed(4)} | ref x ${last[0].toFixed(3)} y ${last[1].toFixed(3)} z ${last[2].toFixed(4)}`);
for (const [key, values] of Object.entries(err)) {
  const peak = at(values, ref.rows.length);
  if (ref.rows.length !== 500 || !Number.isFinite(peak) || peak > 1e-4)
    throw new Error("Unexpected 500-step " + key + " error: " + peak);
}
