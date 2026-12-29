import * as T from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
const $ = (id) => document.getElementById(id),
  [parts, axes, section] = PARTS;
const V = (x = 0, y = 0, z = 0) => new T.Vector3(x, y, z),
  world = ([x, y, z]) => V(x, z, -y);
const clamp = (t) => Math.max(0, Math.min(1, t)),
  ease = (t) => ((t = clamp(t)), t * t * (3 - 2 * t));
const info = [
  [
    "预埋",
    "准备前壳",
    "鸡冠里压入铜螺母",
    "在前壳接缝面找到两个盲孔。各压入一枚 M3 × 4 热熔螺母，冷却后端面齐平。",
    "C",
    "前壳两孔中心距 32 mm",
    "骨架 14 枚铜螺母中，龙骨占 4 枚。鸡冠另装 2 枚。",
  ],
  [
    "后壳",
    "先穿线，再合壳",
    "后壳向前推",
    "拔下电池 XT30 并托稳车身。先把 XT30 和平衡线穿过背部窗口，带尾巴的后壳从车后往前平移。",
    "W",
    "后壳在左，前壳在右",
    "K1 左侧 USB 从侧面开口伸出，别让线束跨在接缝上。",
  ],
  [
    "定位片",
    "翅膀内侧 · 左右各一片",
    "定位片插入后壳",
    "找到两翼内侧的长方槽。将图中绿色定位片的短端对准槽口，沿 12 mm 长边推入约一半。",
    "W",
    "定位片 12 × 10 × 3 mm",
    "留约 6 mm 在外面，扶住两片再套前壳。",
  ],
  [
    "合壳",
    "对齐两翼",
    "前壳套住定位片",
    "让前壳的两个槽同时套住露出的薄片，再把两半轻轻推到接缝贴合。",
    "W",
    "每翼一片，共两片，无需螺母",
    "定位片防止错台，不负责拉紧。卡住就退出检查槽口和线束。",
  ],
  [
    "后底 A",
    "A 组 · 两颗 M3 × 8",
    "后底朝前上方拧",
    "把车架空。尾巴一侧的两颗从底部斜向前上方，各往车身中线收一点，先手拧一两圈。",
    "A",
    "偏离竖直约 13°",
    "先留出对孔的活动量。动画把旋入过程放慢了。",
  ],
  [
    "前底 B",
    "B 组 · 两颗 M3 × 8",
    "前底朝后上方拧",
    "靠嘴的一侧倾角更大。顺着两处螺丝座向后上方拧，也略向中线收。",
    "B",
    "偏离竖直约 30°",
    "四颗底部螺丝都先带上。若刚开始就卡住，退出来重新找正。",
  ],
  [
    "鸡冠 C",
    "C 组 · 两颗 M3 × 8",
    "从背面锁住鸡冠",
    "从后壳鸡冠的两个孔水平向前穿入，拧进前壳预埋的铜螺母。",
    "C",
    "半圆头留在后壳这一侧",
    "用长细杆内六角，粗短批头的握柄可能碰到背部。",
  ],
  [
    "完成",
    "最后检查",
    "交替拧到贴合",
    "扶平两翼接缝，再把六颗螺丝左右、前后交替轻拧到位。确认线束没被夹住。",
    "W",
    "底部四颗固定龙骨，顶部两颗合壳",
    "确认能从后口拔下 XT30。断电后手动转轮、收放腿。若翼边张口，拆开找原因，别硬拉。",
  ],
];
const colors = { A: "#395699", B: "#bd4a20", C: "#335bb2", W: "#17191c" };
const btns = info.map((a, i) => {
  let b = document.createElement("button");
  b.innerHTML = "<i>0" + (i + 1) + "</i>" + a[0];
  $("steps").append(b);
  b.onclick = () => {
    mode(false);
    view("auto");
    set(i, true);
  };
  return b;
});
let t = 0,
  playing = true,
  focus = false,
  cam = "auto",
  xray = false,
  scale = 1,
  step = -1,
  manual = false,
  dirty = true,
  cameraDirty = true;
const sec = 3.75,
  scene = new T.Scene(),
  camera = new T.OrthographicCamera(-1, 1, 1, -1, 0.1, 3500);
let renderer,
  orbit,
  objects = [],
  width = 1,
  height = 1,
  renderOK = false;
const stage = $("stage"),
  slider = $("slider");
function dec(str, C) {
  let d = atob(str),
    a = new Uint8Array(d.length);
  for (let i = 0; i < d.length; i++) a[i] = d.charCodeAt(i);
  return new C(a.buffer);
}
function init() {
  const canvas = $("canvas");
  renderer = new T.WebGLRenderer({ canvas, alpha: true, antialias: true, powerPreference: "low-power" });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  orbit = new OrbitControls(camera, canvas);
  orbit.enablePan = false;
  orbit.minZoom = 0.38;
  orbit.maxZoom = 5;
  orbit.rotateSpeed = 0.85;
  orbit.zoomSpeed = 0.85;
  orbit.addEventListener("start", () => {
    manual = true;
    pause();
    dirty = true;
  });
  orbit.addEventListener("change", () => (dirty = true));
  scene.add(new T.HemisphereLight(0xf8faff, 0xe6eaf2, 1.4));
  const light = (x, y, z, val, col) => {
    let source = new T.DirectionalLight(col, val);
    source.position.set(x, y, z);
    scene.add(source);
  };
  light(5, 7, 3, 1.52, 0xfffcf9);
  light(-4, 2, -5, 0.97, 0xfffdf6);
  light(-3, -6, 3, 0.78, 0xf4faff);
  for (let [name, color, lo, dim, p, n, i] of parts) {
    const g = new T.BufferGeometry(),
      P = dec(p, Uint16Array),
      N = dec(n, Int8Array),
      pos = new Float32Array(P.length),
      normal = new Float32Array(P.length);
    for (let j = 0; j < P.length; j += 3) {
      pos[j] = lo[0] + (P[j] * dim[0]) / 65535;
      pos[j + 1] = lo[2] + (P[j + 2] * dim[2]) / 65535;
      pos[j + 2] = -lo[1] - (P[j + 1] * dim[1]) / 65535;
      normal[j] = N[j] / 127;
      normal[j + 1] = N[j + 2] / 127;
      normal[j + 2] = -N[j + 1] / 127;
    }
    g.setAttribute("position", new T.BufferAttribute(pos, 3));
    g.setAttribute("normal", new T.BufferAttribute(normal, 3));
    g.setIndex(new T.BufferAttribute(dec(i, Uint16Array), 1));
    const shell = /^(front|rear|eye_|beak)/.test(name),
      detail = name.startsWith("detail_");
    const mat = new T.MeshStandardMaterial({
      color: "#" + color,
      roughness: name.startsWith("eye") ? 0.23 : 0.58,
      metalness: /^insert/.test(name) ? 0.23 : 0,
    });
    const m = new T.Mesh(g, mat);
    scene.add(m);
    m.name = name;
    const axis = axes[name.slice(5)];
    const isKey = name.includes("key_");
    if (isKey || axis) {
      mat.emissive.set("#" + color);
      mat.emissiveIntensity = isKey ? 0.29 : 0.12;
    }
    objects.push({
      m,
      name,
      shell,
      detail,
      axis,
      base: axis ? world(axis[0]) : null,
      vec: axis ? world(axis[1]) : null,
    });
  }
  const tex = document.createElement("canvas");
  tex.width = tex.height = 128;
  let ctx = tex.getContext("2d"),
    gr = ctx.createRadialGradient(64, 64, 1, 64, 64, 64);
  gr.addColorStop(0, "rgba(52,40,19,0.24)");
  gr.addColorStop(0.58, "rgba(75,64,34,0.10)");
  gr.addColorStop(1, "rgba(75,64,34,0)");
  ctx.fillStyle = gr;
  ctx.fillRect(0, 0, 128, 128);
  const texture = new T.CanvasTexture(tex);
  for (let z of [-80, 80]) {
    let shadow = new T.Mesh(
      new T.PlaneGeometry(174, 98),
      new T.MeshBasicMaterial({ map: texture, transparent: true, depthWrite: false }),
    );
    shadow.rotation.x = -Math.PI / 2;
    shadow.position.set(0, -132.6, z);
    scene.add(shadow);
    objects.push({ m: shadow, name: "shadow" });
  }
  renderOK = true;
  $("poster").hidden = true;
}
try {
  init();
} catch (err) {
  console.warn("2D mode", err.message);
  $("canvas").hidden = true;
  $("toolbar").hidden = true;
  $("help").textContent = "当前为二维剖面模式";
  $("badge").hidden = true;
}
function resize() {
  width = stage.clientWidth;
  height = stage.clientHeight;
  renderer?.setSize(width, height, false);
  cameraDirty = dirty = true;
}
new ResizeObserver(resize).observe(stage);
resize();
const progress = (idx, delay = 0.13, end = 0.86) => ease((t - idx - delay) / (end - delay));
function motion() {
  const rear = -188 * (1 - progress(1)),
    front = 188 * (1 - progress(3, 0.07, 0.92)),
    key = rear + 38 * (1 - progress(2)),
    nut = 24 * (1 - progress(0, 0.3, 0.9));
  const closing = progress(7, 0.04, 0.4);
  return {
    rear,
    front,
    key,
    nut,
    closing,
    drive: (code, side) => {
      const start = { A: 4, B: 5, C: 6 }[code],
        offset = side > 0 ? 0.2 : 0;
      const lead = progress(start, 0.06 + offset, 0.38 + offset),
        thread = progress(start, 0.4 + offset, 0.73 + offset),
        last = code === "C" ? 0 : 1.4;
      return {
        travel: (1 - lead) * 23 + 5 - thread * (5 - last) - closing * last,
        turn: ((thread * (5 - last) + closing * last) * 2 * Math.PI) / 0.5,
      };
    },
  };
}
function frame3d(v) {
  const f = progress(3, 0.1, 0.86),
    k = progress(2);
  for (const obj of objects) {
    const { m, name, shell, detail, axis, vec, base } = obj;
    if (name === "shadow") {
      m.visible = !focus && camera.position.y > 0 && t >= 1.15;
      continue;
    }
    m.visible = !!detail === focus;
    if (!m.visible) continue;
    m.position.set(0, 0, 0);
    if (detail) {
      // Actual parts are cropped above the middle plane to expose the tongue.
      m.position.x = name === "detail_rear" ? -11 : name === "detail_front" ? 11 - 22 * f : -11 * k;
    } else if (axis) {
      const code = name[5],
        q = v.drive(code, Number(name.slice(6)));
      m.quaternion.setFromAxisAngle(vec, q.turn);
      m.position.copy(base).applyQuaternion(m.quaternion).negate().add(base).addScaledVector(vec, -q.travel);
      m.position.x += code === "B" ? v.front : v.rear;
    } else if (shell) {
      m.position.x = name === "rear" ? v.rear : v.front;
      if (m.material.transparent !== xray) {
        m.material.transparent = xray;
        m.material.depthWrite = !xray;
        m.material.opacity = xray ? 0.17 : 1;
        m.material.needsUpdate = true;
      }
    } else if (name.startsWith("key_")) {
      m.position.x = v.key;
    } else if (name.startsWith("insert_C")) {
      m.position.x = v.front - v.nut;
    }
  }
  if (!manual) {
    let target = V(-18 + (v.rear + v.front) * 0.4, 11, 0),
      dir = V(0.46, 0.21, 1),
      w = 320 + (v.front - v.rear) * 0.92,
      h = 350;
    if (focus) {
      target = V(-13 - 11 * f, 8, 92);
      dir = V(0.26, 1, 0.61);
      w = 65;
      h = 32;
    } else if (cam === "auto") {
      let under = ease((t - 3.85) / 0.33),
        back = ease((t - 5.83) / 0.37),
        done = ease((t - 6.88) / 0.69);
      target
        .lerp(V(-6, -78, 0), under)
        .lerp(V(-13, 140, 0), back)
        .lerp(V(-11, 14, 0), done);
      const mix = (x, y, q) => x + (y - x) * q;
      w = mix(mix(mix(w, 163, under), 121, back), 313, done);
      h = mix(mix(mix(h, 105, under), 83, back), 345, done);
      let sweep = progress(4, 0.83, 1.13);
      dir
        .lerp(V(-0.14 + 0.28 * sweep, -1, 0.32), under)
        .lerp(V(-1, 0.08, 0.06), back)
        .lerp(V(1, 0.32, 0.66), done);
    } else if (cam === "under") {
      dir = V(0.01, -1, 0.085);
      target.y = -46;
      h = 266;
    } else if (cam === "back") {
      dir = V(-1, 0.17, 0.12);
      target.x = v.rear - 13;
      w = 283;
      h = 349;
    }
    let span = Math.max((h / (height - 75)) * height, (w / (width - 24)) * height);
    camera.left = (-span * width) / height / 2;
    camera.right = -camera.left;
    camera.top = span / 2;
    camera.bottom = -span / 2;
    camera.zoom = 1;
    camera.position.copy(target).addScaledVector(dir.normalize(), 975);
    orbit.target.copy(target);
    camera.updateProjectionMatrix();
    camera.lookAt(target);
    orbit.update();
  } else if (cameraDirty) {
    camera.right = (camera.top * width) / height;
    camera.left = -camera.right;
    camera.updateProjectionMatrix();
  }
  cameraDirty = false;
  camera.updateMatrixWorld();
  renderer.render(scene, camera);
  const labels = [];
  function mark(word, x, y, z, col, offset) {
    const pt = V(x, y, z).project(camera);
    const left = (width * (1 + pt.x)) / 2,
      top = (height * (1 - pt.y)) / 2 + offset;
    if (left < 28 || left > width - 28 || top < 49 || top > height - 25) return;
    labels.push(
      '<div class="label" style="left:' + left + "px;top:" + top + "px;--dot:" + col + '">' + word + "</div>",
    );
  }
  if (!manual) {
    if (focus) {
      let y = Math.min(height * 0.19, width * 0.11);
      mark("后壳", -35, 8, 92, "#efae32", -y);
      mark("前壳", 9 - 22 * f, 8, 92, "#e9b62b", -y);
      mark("定位片", -13 - 11 * k, 8, 92, "#536024", y);
    } else if (cam === "auto" && t < 3.82) {
      if (t < 1.58) mark("后壳", v.rear - 56, 137, 0, "#de8d17", -10);
      if (t < 2.95) mark("前壳", v.front + 26, 138, 0, "#fbc63d", -10);
      if (t > 1.75 && t < 3.65) mark("定位片 × 2", -13 + v.key, 8, 92, "#536024", 38);
    } else if (cam === "auto" && t > 4.18 && t < 5.8) {
      mark("A · 后底", -28, -82, -30, colors.A, -9);
      mark("B · 前底", 18, -73, -30, colors.B, -9);
    }
  }
  $("labels").innerHTML = labels.join("");
}
function idx() {
  return Math.max(focus ? 2 : 0, Math.min(focus ? 3 : 7, Math.floor(t)));
}
function detail(v) {
  const i = idx(),
    a = info[i],
    code = a[4],
    sh = section[code],
    col = colors[code];
  if (step !== i) {
    step = i;
    $("topic").textContent = a[1];
    $("num").innerHTML = "<b>0" + (i + 1) + "</b> / 08";
    $("title").textContent = a[2];
    $("copy").textContent = a[3];
    $("keyline").textContent = a[5];
    $("note").textContent = a[6];
    $("sectionTitle").textContent = code === "W" ? "翼内接缝" : code === "C" ? "鸡冠剖面" : "龙骨剖面";
    $("sectionDir").textContent = code === "W" ? "从上往下看" : "左后 · 右前";
    $("badge").textContent = focus ? "右翅膀 · 局部剖开" : a[0];
    document.documentElement.style.setProperty("--accent", col);
    btns.forEach((b, n) => {
      b.classList.toggle("sel", n === i);
      b.setAttribute("aria-pressed", n === i);
    });
    $("prev").disabled = i === (focus ? 2 : 0);
    $("next").disabled = i === (focus ? 3 : 7);
  }
  let content = "";
  const path = (name, x, y, c) => {
    if (sh[name])
      content +=
        '<path d="' +
        sh[name] +
        '" fill="' +
        c +
        '" fill-rule="evenodd" stroke="#544929" stroke-width=".11" stroke-linejoin="round" transform="translate(' +
        x +
        " " +
        y +
        ')"/>';
  };
  let tr;
  if (code === "W") {
    let key = progress(2),
      closing = progress(3, 0.1, 0.86);
    tr = "translate(" + (160 + 11 * closing * 5.4) + " 91) scale(5.4)";
    path("rear", -11, 0, "#f1ad3c");
    path("front", 11 - 22 * closing, 0, "#ffdb72");
    path("key_L", -11 * key, 0, "#acd63c");
  } else {
    const [x, y] = sh.axis;
    let q = v.drive(code, -1).travel,
      gap = i === 0 ? 14 : 0;
    tr =
      code === "C"
        ? "translate(" + (i === 0 ? 137 : 151) + " 86) scale(7.2)"
        : "translate(160 102) scale(7.25)";
    path("base", 0, 0, "#aabdc9");
    path("front", 0, 0, "#ffdc7d");
    path("rear", -gap, 0, "#f0b850");
    path("nut", i === 0 ? -8 * (1 - progress(0, 0.3, 0.9)) : 0, 0, "#b6772b");
    if (i !== 0) {
      q = Math.min(q, 10 + Math.max(0, q - 10) * 0.13);
      path("screw", -x * q, -y * q, col);
    }
  }
  $("diagram").innerHTML = '<g transform="' + tr + '">' + content + "</g>";
  if (!renderOK) {
    let fb = $("fallback");
    if (!fb) {
      fb = document.createElementNS("http://www.w3.org/2000/svg", "svg");
      fb.setAttribute("id", "fallback");
      fb.setAttribute("viewBox", "0 0 320 170");
      fb.style = "position:absolute;inset:16%;width:68%;height:68%;z-index:-1";
      stage.append(fb);
    }
    let show = focus || (t > 1.9 && t < 7.1);
    $("poster").hidden = show;
    fb.style.display = show ? "block" : "none";
    fb.innerHTML = $("diagram").innerHTML;
  }
}
function begin() {
  return focus ? 2 : 0;
}
function end() {
  return focus ? 4 : 8;
}
function refresh() {
  slider.min = begin() * 1000;
  slider.max = end() * 1000;
  slider.value = t * 1000;
  slider.style.setProperty("--val", (100 * (t - begin())) / (end() - begin()) + "%");
  const time = (n) => "0:" + String(Math.round(n * sec)).padStart(2, "0");
  $("clock").textContent = time(t - begin()) + " / " + time(end() - begin());
  const icon = playing ? "M6 4h4v16H6zm8 0h4v16h-4z" : "M6 4l13 8-13 8Z";
  $("play").innerHTML = '<svg viewBox="0 0 24 24"><path d="' + icon + '"/></svg>';
  $("play").ariaLabel = playing ? "暂停" : "播放";
  const v = motion();
  detail(v);
  if (renderOK) frame3d(v);
  dirty = false;
}
function mode(value) {
  focus = value;
  step = -1;
  manual = false;
  dirty = true;
  slider.min = begin() * 1000;
  slider.max = end() * 1000;
  $("jump").lastElementChild.textContent = focus ? "返回整车" : "看定位片特写";
  $("exit").hidden = true;
  $("toolbar").hidden = !renderOK;
  document.querySelector("nav").hidden = focus;
  $("ghost").hidden = focus;
  $("toolbar").style.justifyContent = focus ? "flex-end" : "space-between";
}
function view(name) {
  cam = name;
  manual = false;
  dirty = true;
  document.querySelectorAll("[data-cam]").forEach((b) => b.classList.toggle("sel", b.dataset.cam === cam));
}
function set(u, go = false) {
  t = Math.max(begin(), Math.min(end(), u));
  dirty = true;
  manual = false;
  playing = go && t < end();
}
function pause() {
  playing = false;
  dirty = true;
}
function toggle() {
  if (playing) pause();
  else {
    manual = false;
    if (t >= end()) set(begin(), true);
    else {
      playing = true;
      dirty = true;
    }
  }
}
function jump() {
  if (focus) {
    mode(false);
    view("auto");
    set(3.94, false);
  } else {
    mode(true);
    set(2, true);
  }
}
$("jump").onclick = jump;
$("exit").onclick = jump;
$("reset").onclick = () => view("auto");
$("ghost").onclick = () => {
  xray = !xray;
  $("ghost").classList.toggle("sel", xray);
  $("ghost").setAttribute("aria-pressed", xray);
  dirty = true;
};
$("play").onclick = toggle;
$("replay").onclick = () => set(begin(), true);
$("prev").onclick = () => set(idx() - 1, true);
$("next").onclick = () => set(idx() + 1, true);
$("speed").onclick = () => {
  scale = scale === 1 ? 0.5 : scale === 0.5 ? 1.5 : scale === 1.5 ? 2 : 1;
  $("speed").textContent = scale + "×";
};
slider.oninput = () => set(+slider.value / 1000);
document.querySelectorAll("[data-cam]").forEach((b) => (b.onclick = () => view(b.dataset.cam)));
window.addEventListener("keydown", (e) => {
  if (e.key === " " && e.target.tagName !== "BUTTON") {
    e.preventDefault();
    toggle();
  }
  if (e.key === "ArrowLeft" || e.key === "ArrowRight") {
    e.preventDefault();
    set(t + (e.key === "ArrowLeft" ? -0.12 : 0.12));
  }
  if (e.key === "Escape") {
    if (focus) jump();
    else view("auto");
  }
});
let stamp = null;
function tick(now) {
  let delta = stamp === null ? 0 : Math.min(0.16, (now - stamp) / 1000);
  stamp = now;
  if (playing && !document.hidden) {
    t += (delta * scale) / sec;
    dirty = true;
    if (t >= end()) {
      t = end();
      pause();
    }
  }
  if (dirty) refresh();
  requestAnimationFrame(tick);
}
if (location.hash === "#wing") {
  mode(true);
  t = 2;
}
if (matchMedia("(prefers-reduced-motion: reduce)").matches) playing = false;
refresh();
requestAnimationFrame(tick);
