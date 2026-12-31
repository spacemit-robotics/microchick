// End-to-end check in headless Chrome (CDP, no extra packages): the page loads, real key / mouse events drive the
// robot, falls recover. node web/tests/browser.mjs [outdir]   (needs google-chrome)
import { spawn } from "node:child_process";
import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";

const WEB = path.dirname(path.dirname(fileURLToPath(import.meta.url)));
const OUT = process.argv[2] || "/tmp/chick-browser";
fs.mkdirSync(OUT, { recursive: true });
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const PORT = 8799, DBG = 9333;
const procs = [];
const fail = [];
const check = (ok, what) => { console.log((ok ? "ok   " : "FAIL ") + what); if (!ok) fail.push(what); };

// CI serves the extracted ZIP as a project site. Local runs use the development server.
const pagesRoot = process.env.CHICK_PAGES_ROOT;
const serverArgs = pagesRoot
  ? ["-m", "http.server", String(PORT), "--bind", "127.0.0.1", "--directory", pagesRoot]
  : [path.join(WEB, "serve.py"), "--no-open"];
procs.push(spawn("python3", serverArgs, { env: { ...process.env, PORT: String(PORT) }, stdio: "ignore" }));
const prof = fs.mkdtempSync("/tmp/chick-chrome-");
const CHROME = process.env.CHROME || "google-chrome";
const GL = process.env.SOFTGL === "0" ? [] : ["--use-angle=swiftshader", "--enable-unsafe-swiftshader"];   // works without a GPU
procs.push(spawn(CHROME, ["--headless=new", `--remote-debugging-port=${DBG}`, `--user-data-dir=${prof}`,
  `--window-size=${process.env.WIN || "1280,800"}`, `--force-device-scale-factor=${process.env.DPR || 1}`, ...GL, "--no-first-run", "about:blank"], { stdio: "ignore" }));
const cleanup = () => {
  for (const p of procs) try { p.kill(); } catch {}
  try { fs.rmSync(prof, { recursive: true, force: true, maxRetries: 5 }); } catch {}   // Chrome may still be writing
};
process.on("exit", cleanup);

let tgt;
for (let i = 0; i < 50 && !tgt; i++) {
  await sleep(200);
  try { tgt = await (await fetch(`http://127.0.0.1:${DBG}/json/new?about:blank`, { method: "PUT" })).json(); } catch {}
}
const ws = new WebSocket(tgt.webSocketDebuggerUrl);
await new Promise((r) => ws.addEventListener("open", r));
let seq = 0;
const pending = new Map();
const logs = [];
ws.addEventListener("message", (ev) => {
  const m = JSON.parse(ev.data);
  if (m.id && pending.has(m.id)) { pending.get(m.id)(m); pending.delete(m.id); }
  else if (m.method === "Runtime.consoleAPICalled") logs.push(m.params.type + ": " + m.params.args.map((a) => a.value ?? a.description).join(" "));
  else if (m.method === "Runtime.exceptionThrown") logs.push("EXCEPTION: " + m.params.exceptionDetails.exception?.description);
});
const cdp = (method, params = {}) => new Promise((r) => { const id = ++seq; pending.set(id, r); ws.send(JSON.stringify({ id, method, params })); });
const ev = async (expr) => {
  const r = await cdp("Runtime.evaluate", { expression: expr, returnByValue: true, awaitPromise: true });
  if (r.result.exceptionDetails) throw new Error(expr + ": " + r.result.exceptionDetails.text);
  return r.result.result.value;
};
const st = () => ev("window.__chick.state()");
const shot = async (name) => {
  const r = await cdp("Page.captureScreenshot", { format: "png" });
  fs.writeFileSync(path.join(OUT, name + ".png"), Buffer.from(r.result.data, "base64"));
};
const KEYS = { KeyW: ["w", 87], KeyS: ["s", 83], KeyA: ["a", 65], KeyD: ["d", 68], KeyE: ["e", 69], KeyQ: ["q", 81],
  KeyJ: ["j", 74], KeyF: ["f", 70], Digit1: ["1", 49], Digit2: ["2", 50],
  KeyP: ["p", 80], KeyR: ["r", 82], KeyB: ["b", 66], KeyC: ["c", 67], KeyT: ["t", 84], Space: [" ", 32],
  ShiftLeft: ["Shift", 16], ArrowUp: ["ArrowUp", 38] };
const key = (type, code) => cdp("Input.dispatchKeyEvent", { type, code, key: KEYS[code][0], windowsVirtualKeyCode: KEYS[code][1] });
const tap = async (code) => { await key("keyDown", code); await sleep(60); await key("keyUp", code); await ev("new Promise(done => requestAnimationFrame(() => done(true)))"); };
// Software rendering can take several wall seconds per simulated second.
// Time key holds and settling by the same physics clock that advances the commands.
const simWait = (ms) => ev(`new Promise((resolve, reject) => {
  const { chick } = window.__chick;
  let last = chick.k, remaining = Math.round(${ms} / (1000 * chick.dt));
  const timeout = setTimeout(() => reject(Error("physics stalled")), 60000);
  function frame() {
    if (chick.k < last) {
      clearTimeout(timeout);
      return reject(Error("unexpected reset"));
    }
    remaining -= chick.k - last;
    last = chick.k;
    if (remaining > 0) return requestAnimationFrame(frame);
    clearTimeout(timeout);
    resolve(true);
  }
  frame();
})`);
const hold = async (codes, ms) => { for (const c of codes) await key("keyDown", c); await simWait(ms); for (const c of codes.reverse()) await key("keyUp", c); };

await cdp("Runtime.enable");
await cdp("Page.enable");
const t0 = Date.now();
const site = pagesRoot ? "/microchick/" : "/";
await cdp("Page.navigate", { url: `http://127.0.0.1:${PORT}${site}` });
let up = false;
for (let i = 0; i < 300 && !up; i++) { await sleep(200); up = await ev("!!(window.__chick && window.__chick.state)").catch(() => false); }
check(up, `page up in ${((Date.now() - t0) / 1000).toFixed(1)} s`);
if (!up) { console.log(logs.join("\n")); process.exit(1); }
await simWait(2500);
let s = await st();
await shot("1-start");
check(s.build === "full", "start with assembled shell");
check(!s.down && s.tiltDeg < 10 && Math.abs(s.vFwd) < 0.05, `stands on its own after load: tilt ${s.tiltDeg.toFixed(1)} deg, v ${s.vFwd.toFixed(3)}, fps ${s.fps.toFixed(0)}, sim ${s.simRate.toFixed(2)}x`);

await key("keyDown", "KeyW"); await simWait(2500); s = await st(); await shot("2-forward"); await key("keyUp", "KeyW");
check(Math.abs(s.vFwd - 0.4) < 0.08, `hold W: v ${s.vFwd.toFixed(3)} (cmd ${s.cmd.vx.toFixed(2)})`);
await simWait(1500); s = await st();
check(Math.abs(s.vFwd) < 0.1 && s.cmd.vx === 0, `release W: v ${s.vFwd.toFixed(3)} cmd ${s.cmd.vx} (allow residual speed while settling)`);

await key("keyDown", "ShiftLeft"); await key("keyDown", "ArrowUp"); await simWait(2500); s = await st();
await key("keyUp", "ArrowUp"); await key("keyUp", "ShiftLeft");
check(Math.abs(s.vFwd - 0.8) < 0.12, `Shift+Up: v ${s.vFwd.toFixed(3)}`);
await simWait(2000);
await key("keyDown", "KeyA"); await simWait(2000); s = await st(); await key("keyUp", "KeyA");
check(Math.abs(s.wz - 1.2) < 0.25, `hold A: wz ${s.wz.toFixed(3)}`);
await simWait(1000);
const z0 = (await st()).z;
await hold(["KeyE"], 1500); await simWait(1500); s = await st();
check(s.z > z0 + 0.025, `hold E: height ${(z0 * 1000).toFixed(0)} -> ${(s.z * 1000).toFixed(0)} mm`);
await hold(["KeyQ"], 2500); await simWait(1500); s = await st();
check(s.z < 0.122, `hold Q: height ${(s.z * 1000).toFixed(0)} mm (cmd ${(s.cmd.h * 1000).toFixed(0)})`);
await hold(["KeyE"], 400);

await tap("KeyP"); await simWait(2500); s = await st();
check(!s.down, `push P: still up (tilt ${s.tiltDeg.toFixed(1)})`);

// mouse: grab the robot body and drag it sideways
s = await st();
const [mx, my] = await ev(`window.__chick.screen(${s.x}, ${s.y}, ${s.z + 0.04})`);
const before = await st();
await cdp("Input.dispatchMouseEvent", { type: "mousePressed", x: mx, y: my, button: "left", clickCount: 1 });
await sleep(100);
const g1 = (await st()).grab;
for (let i = 1; i <= 20; i++) { await cdp("Input.dispatchMouseEvent", { type: "mouseMoved", x: mx + 8 * i, y: my, button: "left", buttons: 1 }); await sleep(40); }
await sleep(600);
await shot("3-drag");
const during = await st();
await cdp("Input.dispatchMouseEvent", { type: "mouseReleased", x: mx + 160, y: my, button: "left", clickCount: 1 });
await simWait(2000); s = await st();
const moved = Math.hypot(during.x - before.x, during.y - before.y);
check(g1 && moved > 0.05 && !s.grab, `drag robot: grabbed ${g1}, pulled ${(moved * 100).toFixed(1)} cm, released, down ${s.down}`);

// Orbit from the sky between the HUD and the mode buttons.
const sky = await ev("Math.round(innerWidth / 2)");
check(await ev("document.elementFromPoint(innerWidth / 2, 40)?.tagName === 'CANVAS'"), "orbit starts on canvas");
const az0 = await ev("window.__chick.rig.offset");
await cdp("Input.dispatchMouseEvent", { type: "mousePressed", x: sky, y: 40, button: "left", clickCount: 1 });
for (let i = 1; i <= 10; i++) { await cdp("Input.dispatchMouseEvent", { type: "mouseMoved", x: sky - 15 * i, y: 40, button: "left", buttons: 1 }); await sleep(20); }
await cdp("Input.dispatchMouseEvent", { type: "mouseReleased", x: sky - 150, y: 40, button: "left", clickCount: 1 });
const az1 = await ev("window.__chick.rig.offset");
check(Math.abs(az1 - az0) > 0.5 && !(await st()).grab, `drag empty space orbits: offset ${az0.toFixed(2)} -> ${az1.toFixed(2)}`);

// Forward falls cannot use the rear roller. Only explicit reset should restore the pose.
await tap("KeyR"); await simWait(800);
await ev("(() => { const q = window.__chick.chick.qpos, a = 1.3; q[3] = Math.cos(a / 2); q[4] = 0; q[5] = Math.sin(a / 2); q[6] = 0; })()");   // tipped 75 deg
await simWait(700); s = await st();
const fell = s.down;
await shot("4-fallen");
await simWait(2200); s = await st();
check(fell && s.down && s.limp, "forward fall stays down until explicit reset");
await tap("KeyR"); await simWait(1000);
await tap("KeyF"); await simWait(380); s = await st();
check(s.phase === "fold" && s.pitch < -0.15, "F: resting on rear support");
await shot("4-tail");
await simWait(2500); s = await st();
check(s.phase === "drive" && s.tiltDeg < 15 && !s.down, "F: wheel-driven recovery without a reset");

await tap("KeyB"); await simWait(1200); s = await st(); await shot("5-skeleton");
check(s.build === "skeleton" && !s.down, `B: build ${s.build}, up`);
await tap("KeyB"); await simWait(1000); s = await st(); await shot("6-full");
check(s.build === "full" && !s.down, "B: restore assembled shell");
await tap("KeyC"); s = await st(); check(s.chase === false, "C: chase off"); await tap("KeyC");
await tap("Space"); const p1 = await st(); await sleep(500); const p2 = await st();
check(p1.paused && p1.x === p2.x, "Space: paused, frozen"); await tap("Space");
await tap("KeyT"); s = await st(); check(s.slow, "T: slow motion"); await tap("KeyT");
await tap("KeyR"); await simWait(1000); s = await st(); check(!s.down && s.tiltDeg < 12, "R: reset, standing");

// 10 s free drive with a key pattern, robot must not fall
let falls = 0;
const seqs = [["KeyW"], ["KeyW", "KeyA"], ["KeyS"], ["KeyD"], ["ShiftLeft", "KeyW"], ["KeyW", "KeyD"]];
for (const c of seqs) {
  for (const k of c) await key("keyDown", k);
  for (let i = 0; i < 8; i++) { await simWait(200); if ((await st()).down) falls++; }
  for (const k of c.slice().reverse()) await key("keyUp", k);
}
await simWait(600);
s = await st();
const fr = (await ev("window.__chick.frames()")).slice(-300).sort((a, b) => a - b);
const q = (p) => fr[Math.min(fr.length - 1, Math.floor(p * fr.length))].toFixed(1);
check(falls === 0, `driving pattern ~10 s: falls ${falls}; sim ${s.simRate.toFixed(2)}x real time, physics ${s.stepMs?.toFixed(2)} ms/frame`);
console.log(`     frame interval over the last ${fr.length} frames: p50 ${q(0.5)} ms, p95 ${q(0.95)} ms, max ${fr[fr.length - 1].toFixed(1)} ms, >25 ms: ${fr.filter((x) => x > 25).length}`);
await shot("6-end");
// Verify J uses the normal policy and cannot be triggered in high speed mode.
await tap("KeyR"); await simWait(1000);
await tap("KeyJ"); await simWait(350); s = await st();
check(s.mode === "v9a" && s.jump === "crouch", "J: crouch on v9a");
await tap("Digit2");
check((await st()).mode === "v9a", "reject mode switch mid-jump");
await simWait(2800); s = await st();
check(!s.down && s.mode === "v5" && s.jump === "idle" && s.peak > 0.025 && s.tiltDeg < 15, "J: take-off and balanced landing");

// Keep the key down through take-off, landing and the hand-off back to v5.
await tap("KeyR"); await simWait(1000);
await key("keyDown", "KeyW"); await simWait(2300);
const rolling = await st();
await tap("KeyJ"); await simWait(450); s = await st();
check(s.mode === "v9a" && s.jump === "crouch" && Math.abs(s.cmd.vx - 0.3) < 1e-6 && s.vFwd > 0.1, "W + J: crouch without stopping");
await simWait(3000); s = await st();
await key("keyUp", "KeyW");
check(!s.down && s.mode === "v5" && s.jump === "idle" && s.peak > 0.025 && s.vFwd > 0.2 &&
      Math.hypot(s.x - rolling.x, s.y - rolling.y) > 0.6, "W + J: drive through landing");
await simWait(2000);
check(Math.abs((await st()).vFwd) < 0.12, "release W to brake after a jump");

// Switch from rest, accelerate, reject mode changes in motion, then brake.
await tap("KeyR"); await simWait(1000);
await tap("Digit2"); s = await st();
check(s.mode === "v13p4", "2: high-speed policy");
await tap("KeyJ"); await simWait(120);
check((await st()).jump === "idle" && await ev("document.getElementById('jump').disabled"), "4 m/s blocks button and J");
await hold(["ShiftLeft", "KeyW"], 6900); s = await st();
check(s.cmd.vx > 3.9 && Math.abs(s.vFwd - 4) < 0.15 && !s.down, "v13p4 forward speed " + s.vFwd.toFixed(3));
await tap("Digit1");
check((await st()).mode === "v13p4", "cannot switch policy at speed");
await simWait(5000); s = await st();
check(!s.down && Math.abs(s.vFwd) < 0.15, "brake to rest");
await tap("Digit1");
check((await st()).mode === "v5", "1: return to normal");
const errs = logs.filter((l) => /error|EXCEPTION/i.test(l));
check(errs.length === 0, `console errors: ${errs.length}` + (errs.length ? "\n  " + errs.join("\n  ") : ""));
console.log(fail.length ? `${fail.length} FAILED` : "ALL BROWSER CHECKS PASSED", "- screenshots in", OUT);
ws.close();
process.exit(fail.length ? 1 : 0);
