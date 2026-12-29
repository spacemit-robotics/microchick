// Drive a command schedule headless; print tracking and the step cost.
import { makeChick } from "./load.mjs";

const build = process.argv[2] || "skeleton";
const { chick } = await makeChick({ build });
const sched = [[2, 0, 0, 0.1325], [3, 0.4, 0, 0.1325], [3, 0.8, 0, 0.1325], [3, -0.4, 0, 0.1325], [3, 0, 1.5, 0.1325],
               [3, 0.5, 1.0, 0.1325], [3, 0, 0, 0.115], [3, 0, 0, 0.17], [2, 0, 0, 0.1325]];
let t0 = performance.now(), steps = 0, falls = 0;
for (const [secs, vx, wz, h] of sched) {
  chick.cmd = { vx, wz, h };
  let sv = 0, sw = 0, sz = 0, n = 0, maxTilt = 0;
  for (let i = 0; i < secs / chick.dt; i++) {
    chick.step(); steps++;
    const s = chick.measure();
    if (s.gz > -0.6 || s.z < 0.07) { falls++; chick.reset(s.x, s.y, s.yaw); }
    if (i * chick.dt > secs - 1) { sv += s.vFwd; sw += s.wz; sz += s.z; n++; }
    maxTilt = Math.max(maxTilt, s.tiltDeg);
  }
  console.log(`cmd vx ${vx.toFixed(2)} wz ${wz.toFixed(2)} h ${h.toFixed(4)} -> last 1 s: v ${(sv / n).toFixed(3)} wz ${(sw / n).toFixed(3)} z ${(sz / n).toFixed(4)}  max tilt ${maxTilt.toFixed(1)} deg`);
}
const ms = performance.now() - t0;
console.log(`${build}: falls ${falls}, ${steps} steps in ${ms.toFixed(0)} ms = ${(1000 * ms / steps).toFixed(1)} us/step (realtime x${(steps * chick.dt * 1000 / ms).toFixed(1)})`);
if (falls || !Number.isFinite(chick.measure().z)) throw new Error("Unstable drive: " + build);
