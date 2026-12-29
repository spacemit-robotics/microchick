// Microchick - play the trained policy in the browser.
// MuJoCo (WASM) steps the training physics in real time inside the animation frame, three.js draws the CAD model.
import * as THREE from "three";
import loadMujoco from "mujoco";
import { Chick } from "./chick.js";

THREE.Object3D.DEFAULT_UP.set(0, 0, 1);                     // MuJoCo is z-up

// ---------------------------------------------------------------- tuning
const V_SLOW = 0.4;
const W_SLOW = 1.2, W_FAST = 2.0;                           // rad/s (training range +-2.0)
const VX_ACC = 1.0, WZ_ACC = 4.0;                           // command slew = microchick.control.config (the pad on the robot)
const H_RATE = 0.06;                                        // m/s while Q / E are held
const PAD_DEAD = 0.12;

const $ = (id) => document.getElementById(id);
const status = (t) => { $("load-text").textContent = t; };
const sleepFrame = () => new Promise((r) => requestAnimationFrame(() => r()));

// ---------------------------------------------------------------- loading
async function fetchBytes(url, onDone) {
  const r = await fetch(url);
  if (!r.ok) throw new Error(url + ": " + r.status);
  const b = new Uint8Array(await r.arrayBuffer());
  onDone(b.length);
  return b;
}

async function load() {
  status("加载物理引擎…");
  const [mujoco, scene, xml] = await Promise.all([
    loadMujoco(),
    fetch("assets/scene.json").then((r) => r.json()),
    fetch("assets/chick.xml").then((r) => r.text()),
  ]);
  let got = 0;
  const n = scene.meshes.length;
  const files = await Promise.all(scene.meshes.map((f) => fetchBytes("assets/meshes/" + f, () => {
    got++;
    status(`加载模型 ${got}/${n}`);
    $("load-bar").style.width = `${(100 * got) / n}%`;
  }).then((b) => [f, b])));
  status("编译模型…");
  await sleepFrame();
  const chick = new Chick(mujoco, scene, xml, new Map(files), { build: "full" });
  return { mujoco, scene, chick };
}

// ---------------------------------------------------------------- scene
function groundTexture(renderer) {
  const c = document.createElement("canvas");
  c.width = c.height = 512;
  const g = c.getContext("2d");
  g.fillStyle = "#d9dcd6";
  g.fillRect(0, 0, 512, 512);
  g.fillStyle = "#cfd2cb";                                   // 0.5 m checker inside each 1 m tile
  g.fillRect(0, 0, 256, 256);
  g.fillRect(256, 256, 256, 256);
  g.strokeStyle = "rgba(90,95,90,0.35)";
  g.lineWidth = 3;
  g.strokeRect(0, 0, 512, 512);
  g.strokeStyle = "rgba(90,95,90,0.12)";
  g.lineWidth = 2;
  for (const x of [128, 256, 384]) {
    g.beginPath(); g.moveTo(x, 0); g.lineTo(x, 512); g.stroke();
    g.beginPath(); g.moveTo(0, x); g.lineTo(512, x); g.stroke();
  }
  const t = new THREE.CanvasTexture(c);
  t.wrapS = t.wrapT = THREE.RepeatWrapping;
  t.anisotropy = renderer.capabilities.getMaxAnisotropy();
  t.colorSpace = THREE.SRGBColorSpace;
  return t;
}

function buildRobot(mujoco, chick, scene3) {
  const m = chick.model;
  const MESH = mujoco.mjtGeom.mjGEOM_MESH.value;
  const geoms = [];
  const cache = new Map();
  const vert = m.mesh_vert, face = m.mesh_face, nrm = m.mesh_normal, fn = m.mesh_facenormal;
  for (let g = 0; g < m.ngeom; g++) {
    if (m.geom_type[g] !== MESH || m.geom_group[g] !== 1) continue;
    const id = m.geom_dataid[g];
    let geo = cache.get(id);
    if (!geo) {
      const va = m.mesh_vertadr[id], fa = m.mesh_faceadr[id], nf = m.mesh_facenum[id], na = m.mesh_normaladr[id];
      const pos = new Float32Array(nf * 9), nor = new Float32Array(nf * 9);
      const hasN = m.mesh_normalnum[id] > 0;
      for (let f = 0; f < nf; f++) {
        for (let k = 0; k < 3; k++) {
          const vi = va + face[3 * (fa + f) + k], o = 9 * f + 3 * k;
          pos[o] = vert[3 * vi]; pos[o + 1] = vert[3 * vi + 1]; pos[o + 2] = vert[3 * vi + 2];
          if (hasN) {
            const ni = na + fn[3 * (fa + f) + k];
            nor[o] = nrm[3 * ni]; nor[o + 1] = nrm[3 * ni + 1]; nor[o + 2] = nrm[3 * ni + 2];
          }
        }
      }
      geo = new THREE.BufferGeometry();
      geo.setAttribute("position", new THREE.BufferAttribute(pos, 3));
      if (hasN) geo.setAttribute("normal", new THREE.BufferAttribute(nor, 3));
      else geo.computeVertexNormals();
      geo.computeBoundingSphere();
      cache.set(id, geo);
    }
    const rgba = m.geom_rgba.slice(4 * g, 4 * g + 4);
    const col = new THREE.Color().setRGB(rgba[0], rgba[1], rgba[2], THREE.SRGBColorSpace);
    const mat = new THREE.MeshStandardMaterial({ color: col, roughness: 0.62, metalness: 0.05 });
    const mesh = new THREE.Mesh(geo, mat);
    mesh.matrixAutoUpdate = false;
    mesh.castShadow = mesh.receiveShadow = true;
    mesh.userData = { geom: g, body: m.geom_bodyid[g], name: mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM.value, g) };
    scene3.add(mesh);
    geoms.push(mesh);
  }
  return geoms;
}

function syncRobot(chick, meshes) {
  const P = chick.data.geom_xpos, R = chick.data.geom_xmat;
  for (const mesh of meshes) {
    const g = mesh.userData.geom, p = 3 * g, r = 9 * g;
    mesh.matrix.set(R[r], R[r + 1], R[r + 2], P[p],
                    R[r + 3], R[r + 4], R[r + 5], P[p + 1],
                    R[r + 6], R[r + 7], R[r + 8], P[p + 2],
                    0, 0, 0, 1);
    mesh.matrixWorldNeedsUpdate = true;
  }
}

function showBuild(chick, meshes) {
  const hide = new Set(chick.scene.builds[chick.build].hide);
  for (const mesh of meshes) mesh.visible = !hide.has(mesh.userData.name);
}

// ---------------------------------------------------------------- camera: orbit around the robot, optional chase
class CameraRig {
  constructor(camera) {
    this.cam = camera;
    this.chase = true;
    this.offset = Math.PI - 0.60;                                    // azimuth relative to "behind the robot" (chase on)
    this.azWorld = 0;                                      // azimuth when chase is off
    this.el = 0.30; this.dist = 0.85;
    this.cur = { az: null, el: this.el, dist: this.dist };
    this.tgt = new THREE.Vector3(0, 0, 0.12);
    this.yawU = null;                                      // unwrapped, smoothed robot heading
  }
  update(dt, s) {
    if (this.yawU === null) this.yawU = s.yaw;
    const dy = Math.atan2(Math.sin(s.yaw - this.yawU), Math.cos(s.yaw - this.yawU));
    this.yawU += dy * (1 - Math.exp(-dt / 0.45));
    const azGoal = this.chase ? this.yawU + Math.PI + this.offset : this.azWorld;
    const k = 1 - Math.exp(-dt / 0.09);
    if (this.cur.az === null) this.cur.az = azGoal;
    this.cur.az += (azGoal - this.cur.az) * k;
    this.cur.el += (this.el - this.cur.el) * k;
    this.cur.dist += (this.dist - this.cur.dist) * k;
    const kp = 1 - Math.exp(-dt / 0.08);
    this.tgt.x += (s.x - this.tgt.x) * kp;
    this.tgt.y += (s.y - this.tgt.y) * kp;
    this.tgt.z += (Math.max(0.08, s.z * 0.85) - this.tgt.z) * kp;
    const { az, el, dist } = this.cur;
    this.cam.position.set(this.tgt.x + dist * Math.cos(el) * Math.cos(az),
                          this.tgt.y + dist * Math.cos(el) * Math.sin(az),
                          this.tgt.z + dist * Math.sin(el));
    this.cam.lookAt(this.tgt);
  }
  rotate(dAz, dEl) {
    if (this.chase) this.offset += dAz; else this.azWorld += dAz;
    this.el = Math.min(1.35, Math.max(0.05, this.el + dEl));
  }
  zoom(f) { this.dist = Math.min(5, Math.max(0.3, this.dist * f)); }
  toggleChase() {
    if (this.chase) this.azWorld = this.cur.az;            // keep the view where it is
    else this.offset = this.cur.az - this.yawU - Math.PI;
    this.chase = !this.chase;
  }
}

// ---------------------------------------------------------------- input
const keys = new Set();
const pressed = [];
const BLOCK = new Set(["ArrowUp", "ArrowDown", "ArrowLeft", "ArrowRight", "Space", "Backspace"]);
window.addEventListener("keydown", (e) => {
  if (e.metaKey || e.ctrlKey || e.altKey) return;
  if (["BUTTON", "SUMMARY"].includes(e.target.tagName) && ["Space", "Enter"].includes(e.code)) return;
  if (BLOCK.has(e.code)) e.preventDefault();
  if (!e.repeat) pressed.push(e.code);
  keys.add(e.code);
});
window.addEventListener("keyup", (e) => keys.delete(e.code));
window.addEventListener("blur", () => keys.clear());       // no stuck keys after switching windows
document.addEventListener("visibilitychange", () => keys.clear());
const held = (...codes) => codes.some((c) => keys.has(c));

const dead = (x) => (Math.abs(x) < PAD_DEAD ? 0 : (x - Math.sign(x) * PAD_DEAD) / (1 - PAD_DEAD));
let padPrev = [];
function readPad() {
  const pads = navigator.getGamepads ? navigator.getGamepads() : [];
  const p = Array.from(pads || []).find((x) => x && x.connected);
  if (!p) { padPrev = []; return null; }
  const btn = (i) => (p.buttons[i] ? p.buttons[i].value : 0);
  const now = p.buttons.map((b) => b.pressed);
  const edge = (i) => now[i] && !padPrev[i];
  const r = { lx: dead(p.axes[0] || 0), ly: dead(p.axes[1] || 0), rx: dead(p.axes[2] || 0), ry: dead(p.axes[3] || 0),
              lt: btn(6), rt: btn(7), a: edge(0), b: edge(1), x: edge(2), y: edge(3), start: edge(9), id: p.id };
  padPrev = now;
  return r;
}

const approach = (x, goal, rate, dt) => x + Math.max(-rate * dt, Math.min(rate * dt, goal - x));

// ---------------------------------------------------------------- main
async function main() {
  const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: "high-performance" });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  renderer.setSize(window.innerWidth, window.innerHeight);
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.05;
  document.body.prepend(renderer.domElement);

  const scene3 = new THREE.Scene();
  const sky = new THREE.Color(0xe3e8ee);
  scene3.background = sky;
  scene3.fog = new THREE.Fog(sky, 7, 26);
  const camera = new THREE.PerspectiveCamera(45, window.innerWidth / window.innerHeight, 0.02, 60);
  scene3.add(new THREE.HemisphereLight(0xffffff, 0x9a9580, 1.5));
  const sun = new THREE.DirectionalLight(0xffffff, 2.4);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  Object.assign(sun.shadow.camera, { left: -0.7, right: 0.7, top: 0.7, bottom: -0.7, near: 0.1, far: 8 });
  sun.shadow.bias = -0.0004;
  sun.shadow.normalBias = 0.01;
  scene3.add(sun, sun.target);

  const ground = new THREE.Mesh(new THREE.PlaneGeometry(80, 80),
    new THREE.MeshStandardMaterial({ map: groundTexture(renderer), roughness: 0.95, metalness: 0 }));
  ground.material.map.repeat.set(80, 80);
  ground.receiveShadow = true;
  scene3.add(ground);

  const { mujoco, chick } = await load();
  const meshes = buildRobot(mujoco, chick, scene3);
  showBuild(chick, meshes);
  const rig = new CameraRig(camera);

  // grab visual
  const grabLine = new THREE.Line(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]),
                                  new THREE.LineBasicMaterial({ color: 0xff6a00, depthTest: false }));
  const grabDot = new THREE.Mesh(new THREE.SphereGeometry(0.008, 16, 12),
                                 new THREE.MeshBasicMaterial({ color: 0xff6a00, depthTest: false }));
  grabLine.renderOrder = grabDot.renderOrder = 10;
  grabLine.visible = grabDot.visible = false;
  scene3.add(grabLine, grabDot);

  // ---- mouse: drag the robot = pull it; drag elsewhere = orbit; wheel = zoom
  const ray = new THREE.Raycaster();
  const ndc = new THREE.Vector2();
  const plane = new THREE.Plane();
  const hitP = new THREE.Vector3();
  let drag = null;                                          // {mode: "grab"|"orbit", x, y}
  const el = renderer.domElement;
  const setNdc = (e) => ndc.set((e.clientX / window.innerWidth) * 2 - 1, -(e.clientY / window.innerHeight) * 2 + 1);
  el.addEventListener("contextmenu", (e) => e.preventDefault());
  el.addEventListener("pointerdown", (e) => {
    el.setPointerCapture(e.pointerId);
    setNdc(e);
    ray.setFromCamera(ndc, camera);
    const hit = e.button === 0 ? ray.intersectObjects(meshes.filter((m) => m.visible), false)[0] : null;
    if (hit) {
      chick.startGrab(hit.object.userData.body, [hit.point.x, hit.point.y, hit.point.z]);
      plane.setFromNormalAndCoplanarPoint(camera.getWorldDirection(new THREE.Vector3()).negate(), hit.point);
      drag = { mode: "grab" };
      el.style.cursor = "grabbing";
    } else {
      drag = { mode: "orbit", x: e.clientX, y: e.clientY };
    }
  });
  el.addEventListener("pointermove", (e) => {
    if (!drag) return;
    if (drag.mode === "orbit") {
      rig.rotate(-(e.clientX - drag.x) * 0.006, (e.clientY - drag.y) * 0.005);
      drag.x = e.clientX; drag.y = e.clientY;
    } else if (chick.grab) {
      setNdc(e);
      ray.setFromCamera(ndc, camera);
      if (ray.ray.intersectPlane(plane, hitP)) {
        chick.grab.target[0] = hitP.x; chick.grab.target[1] = hitP.y; chick.grab.target[2] = Math.max(0.01, hitP.z);
      }
    }
  });
  const endDrag = () => { drag = null; chick.grab = null; el.style.cursor = ""; };
  el.addEventListener("pointerup", endDrag);
  el.addEventListener("pointercancel", endDrag);
  el.addEventListener("wheel", (e) => { e.preventDefault(); rig.zoom(Math.exp(e.deltaY * 0.0012)); }, { passive: false });

  window.addEventListener("resize", () => {
    camera.aspect = window.innerWidth / window.innerHeight;
    camera.updateProjectionMatrix();
    renderer.setSize(window.innerWidth, window.innerHeight);
  });

  // ---- game state
  const cmd = chick.cmd;
  let paused = false, slow = false, budget = 0, toast = "", toastT = 0;
  const say = (t, secs = 1.6) => { toast = t; toastT = secs; };
  let restoreHeight = false;
  const resetHere = () => {
    const s = chick.measure();
    chick.reset(s.x, s.y, s.yaw);
    restoreHeight = false;
    budget = 0;
  };
  function selectMode(mode) {
    if (chick.mode === mode) return;
    const s = chick.measure();
    if (chick.jump.active || chick.recovery.phase !== "drive" || chick.grab || Math.abs(s.vFwd) > 0.15 ||
        Math.abs(s.wz) > 0.4 || cmd.vx || cmd.wz || s.tiltDeg > 20) {
      say("请先松开方向键，等小鸡站稳再切换");
      return;
    }
    chick.setPolicy(mode);
    for (const key of ["v5", "v13p4"]) $(key).setAttribute("aria-pressed", String(key === mode));
    $("hint").textContent = mode === "v13p4" ? "按住 Shift + W 约 6 秒加速至 4 m/s" : "按住 Shift + W 加速，松开减速";
    say(mode === "v13p4" ? "高速 · v13p4" : "常规 · v5");
  }
  for (const [id, key] of Object.entries({ v5: "Digit1", jump: "KeyJ", v13p4: "Digit2", rise: "KeyF", reset: "KeyR" })) {
    $(id).onclick = () => { $(id).blur(); pressed.push(key); };
  }
  // Keep Space available for pause after a pointer click, but preserve keyboard focus.
  $("balance").querySelector("summary").onclick = e => { if (e.detail) e.currentTarget.blur(); };
  let fps = 60, simRate = 1, last = performance.now(), hudT = 0, simDone = 0, simWall = 0;
  const frameMs = new Float32Array(600);                     // frame intervals (tests: pacing)
  let frameN = 0;

  $("loading").classList.add("done");
  $("hud").classList.remove("hidden");
  $("help").classList.remove("hidden");
  $("tools").classList.remove("hidden");

  function handlePressed(pad) {
    const act = new Set(pressed.splice(0));
    if (pad) {
      if (pad.a) act.add("KeyR");
      if (pad.x) act.add("KeyP");
      if (pad.y) act.add("KeyB");
      if (pad.b) act.add("KeyC");
      if (pad.start) act.add("Space");
    }
    if (act.has("KeyR") || act.has("Backspace")) { resetHere(); say("已重置姿态"); }
    if (act.has("Digit1")) selectMode("v5");
    if (act.has("Digit2")) selectMode("v13p4");
    if (act.has("KeyJ") && !chick.jump.active) {
      if (chick.mode === "v13p4") say("高速模式禁跳，停稳后按 1 切回常规");
      else if (paused) say("请先按空格继续");
      else if (chick.jump.begin()) restoreHeight = false;
      else say("请先停止转向，保持直行或站稳再跳");
    }
    if (act.has("KeyF")) {
      if (chick.build !== "full") say("按 B 切换到带尾巴的整机");
      else if (paused) say("请先按空格继续");
      else if (!chick.recovery.begin(true)) say("请先松开方向键，等小鸡站稳");
    }
    if (act.has("KeyP") && !chick.jump.active) {
      const a = Math.random() * 2 * Math.PI, v = 0.5;
      chick.push(v * Math.cos(a), v * Math.sin(a));
      say("推一下 0.5 m/s");
    }
    if (act.has("KeyB") && !chick.jump.active) {
      const next = chick.build === "skeleton" ? "full" : "skeleton";
      chick.setBuild(next);
      resetHere();
      showBuild(chick, meshes);
      say(next === "skeleton" ? "骨架构型" : "整机构型（前后分壳）");
    }
    if (act.has("KeyC")) { rig.toggleChase(); say(rig.chase ? "视角跟随车头" : "视角固定方向"); }
    if (act.has("KeyT")) { slow = !slow; say(slow ? "慢动作 0.25x" : "正常速度"); }
    if (act.has("Space")) { paused = !paused; say(paused ? "暂停" : "继续"); }
    if (act.has("KeyH")) $("help").classList.toggle("hidden");
  }

  function frame(now) {
    const raw = (now - last) / 1000, dt = Math.min(raw, 0.1);
    frameMs[frameN++ % 600] = now - last;
    last = now;
    fps += (1 / Math.max(dt, 1e-3) - fps) * 0.05;
    const pad = readPad();
    handlePressed(pad);

    // command from keys / pad, slewed like the robot's pad input
    const fast = held("ShiftLeft", "ShiftRight");
    let f = (held("KeyW", "ArrowUp") ? 1 : 0) - (held("KeyS", "ArrowDown") ? 1 : 0);
    let t = (held("KeyA", "ArrowLeft") ? 1 : 0) - (held("KeyD", "ArrowRight") ? 1 : 0);
    const high = chick.mode === "v13p4";
    const top = high ? 4 : chick.S.VX_MAX, back = high ? 1 : chick.S.VX_MAX;
    let vGoal = f * (fast ? (f < 0 ? back : top) : V_SLOW), wGoal = t * (fast ? W_FAST : W_SLOW);
    let hDir = (held("KeyE") ? 1 : 0) - (held("KeyQ") ? 1 : 0);
    if (pad) {
      if (pad.ly || pad.lx) { vGoal = -pad.ly * (pad.ly > 0 ? back : top); wGoal = -pad.lx * W_FAST; }
      if (pad.rx || pad.ry) rig.rotate(-pad.rx * 2.2 * dt, pad.ry * 1.5 * dt);
      hDir += pad.rt - pad.lt;
    }

    if (chick.jump.active) chick.jump.goal = vGoal;

    // physics in real time (1 ms steps; at most 0.1 s per frame)
    if (!paused) {
      const t0 = performance.now();
      budget += dt * (slow ? 0.25 : 1);
      const n = Math.min(Math.floor(budget / chick.dt + 1e-9), 120);
      chick.checkViews();
      for (let i = 0; i < n; i++) {
        const phase = chick.recovery.phase;
        if (phase === "drive" && !chick.jump.active) {
          // Slew with simulation time, including slow motion and uneven frame intervals.
          const brake = vGoal * cmd.vx < 0 || Math.abs(vGoal) < Math.abs(cmd.vx);
          cmd.vx = approach(cmd.vx, vGoal, high ? (brake ? 1.5 : 0.7) : VX_ACC, chick.dt);
          const turn = high ? Math.min(W_FAST, 2 / Math.max(0.01, Math.abs(cmd.vx))) : W_FAST;
          cmd.wz = approach(cmd.wz, Math.max(-turn, Math.min(turn, wGoal)), WZ_ACC, chick.dt);
          if (hDir) restoreHeight = false;
          if (restoreHeight) {
            cmd.h = approach(cmd.h, chick.S.H_STAND, H_RATE, chick.dt);
            if (cmd.h === chick.S.H_STAND) restoreHeight = false;
          } else cmd.h = Math.min(chick.S.H_MAX, Math.max(chick.S.H_MIN, cmd.h + hDir * H_RATE * chick.dt));
        }
        chick.step();
        if (phase === "brake" && chick.recovery.phase === "drive") {
          restoreHeight = true;
          say("已恢复平衡");
        }
      }
      budget -= n * chick.dt;
      if (budget > 0.02) budget = 0.02;
      simDone += n * chick.dt; simWall += raw;
      chick.stepMs = performance.now() - t0;
    }

    const s = chick.measure();
    syncRobot(chick, meshes);
    rig.update(dt, s);
    sun.position.set(s.x + 1.2, s.y - 1.6, 3.0);
    sun.target.position.set(s.x, s.y, 0);
    ground.position.set(Math.round(s.x), Math.round(s.y), 0);   // endless floor: snap the 80 m plane to 1 m tiles
    if (chick.grab) {
      const g = chick.grab, pos = grabLine.geometry.attributes.position;
      pos.setXYZ(0, g.point[0], g.point[1], g.point[2]);
      pos.setXYZ(1, g.target[0], g.target[1], g.target[2]);
      pos.needsUpdate = true;
      grabDot.position.set(g.target[0], g.target[1], g.target[2]);
    }
    grabLine.visible = grabDot.visible = !!chick.grab;
    renderer.render(scene3, camera);

    hudT -= dt;
    toastT -= dt;
    if (hudT <= 0) {
      hudT = 0.1;
      if (simWall > 0.5) { simRate = simDone / simWall; simDone = simWall = 0; }
      hud(s, pad);
    }
    requestAnimationFrame(frame);
  }

  function hud(s, pad) {
    const bar = (v, max) => {
      const w = Math.min(1, Math.abs(v) / max) * 50;
      return `<span class="bar"><span style="left:${v >= 0 ? 50 : 50 - w}%;width:${w}%"></span></span>`;
    };
    $("hud-main").innerHTML =
      `<div><b>前进</b>${bar(s.vFwd, chick.mode === "v13p4" ? 4 : chick.S.VX_MAX)}<span class="num">${s.vFwd.toFixed(2)}</span><span class="dim"> / ${cmd.vx.toFixed(2)} m/s</span></div>` +
      `<div><b>转向</b>${bar(s.wz, W_FAST)}<span class="num">${s.wz.toFixed(2)}</span><span class="dim"> / ${cmd.wz.toFixed(2)} rad/s</span></div>` +
      `<div><b>高度</b>${bar(s.z - 0.112, 0.07)}<span class="num">${(s.z * 1000).toFixed(0)}</span><span class="dim"> / ${(cmd.h * 1000).toFixed(0)} mm</span></div>` +
      `<div><b>倾角</b>${bar(s.tiltDeg, 45)}<span class="num">${s.tiltDeg.toFixed(0)}°</span></div>`;
    $("hud-sub").textContent = `${chick.build === "skeleton" ? "骨架" : "整机模型"} ${chick.mass.toFixed(2)} kg · 策略 ${chick.mode}` +
      ` · ${fps.toFixed(0)} fps · 物理 ${(slow ? simRate / 0.25 : simRate).toFixed(2)}x 实时${slow ? "（慢动作）" : ""}` +
      (pad ? " · 手柄已连接" : "");
    const recovery = { fold: "收腿 · 尾部支撑", lift: "车轮发力", brake: "制动平衡",
                       down: chick.recovery.reason + " · 按 R 重置" };
    const jumping = chick.jump.active;
    const normal = chick.mode !== "v13p4";
    const busy = chick.recovery.phase !== "drive" || jumping;
    $("jump").disabled = !normal || busy || paused;
    $("jump").title = normal ? "直行或静止时按 J 跳跃" : "高速模式禁跳";
    $("rise").disabled = chick.build !== "full" || busy || paused;
    $("v5").disabled = $("v13p4").disabled = busy;
    const stage = { approach: "减速准备", crouch: "下蹲蓄力", push: "起跳", air: "腾空", land: "落地缓冲", balance: "恢复平衡" };
    $("jump").textContent = normal ? stage[chick.jump.phase] || "跳跃 · J" : "高速禁跳";
    const jumpMsg = chick.jump.phase === "balance"
      ? "双轮最大离地 " + Math.round(chick.jump.peak * 1000) + " mm" : stage[chick.jump.phase];
    const msg = paused ? "暂停 — 空格继续" : recovery[chick.recovery.phase] || jumpMsg || (toastT > 0 ? toast : "");
    $("toast").textContent = msg;
    $("toast").classList.toggle("show", !!msg);
  }

  requestAnimationFrame((t) => { last = t; requestAnimationFrame(frame); });
  window.__chick = {                                                      // for tests/browser.mjs
    chick, cmd, rig,
    frames: () => Array.from(frameMs.slice(0, Math.min(frameN, 600))),
    state: () => ({ ...chick.measure(), fps, simRate, stepMs: chick.stepMs, paused, slow, down: chick.limp, phase: chick.recovery.phase, mode: chick.mode,
                    jump: chick.jump.phase, peak: chick.jump.peak,
                    build: chick.build, chase: rig.chase, grab: !!chick.grab, limp: chick.limp, cmd: { ...cmd } }),
    screen: (x, y, z) => {
      const v = new THREE.Vector3(x, y, z).project(camera);
      return [((v.x + 1) / 2) * window.innerWidth, ((1 - v.y) / 2) * window.innerHeight];
    },
  };
}

main().catch((e) => {
  console.error(e);
  status("出错了：" + e.message);
  $("load-text").classList.add("err");
});
