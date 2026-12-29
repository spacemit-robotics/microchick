import { cableColors, circuits, hipViews, landmarks, diagram } from "./connections.js";
import * as T from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";

const $ = (id) => document.getElementById(id);
const chapters = ["整机", "底盘", "四连杆", "车轮", "电气", "走线", "合壳"];
// chapter, short title, hardware, instruction, check, eye direction in the robot frame
const steps = [
  [
    0,
    "从骨架到整机",
    "6 章 · 19 步　/　黄色前后分壳",
    "拖动下方滑块拆开整车，点选零件看名称。按章节查看装配过程，或从底盘开始连续播放。",
    "先装骨架、轮腿和电气，再合外壳。左右按小鸡面朝的方向区分。",
    [0.95, 1.68, 0.39],
  ],
  [
    1,
    "底盘预埋",
    "M3×4 热熔铜螺母 × 10",
    "每半边底盘装 5 枚。桅杆顶面 2 枚向下压，U 轴凸台 1 枚从外侧压，龙骨底部 2 枚沿斜孔压入。",
    "压至端面齐平。U 轴是通孔，注意压入深度。大腿、连杆和鸡冠的铜螺母分别在后续步骤显示。",
    [0.6, 1, 0.5],
  ],
  [
    1,
    "固定髋电机",
    "J3507 × 2　/　M3×8 沉头 × 8",
    "两半底盘先分开。电机插口朝下，从套筒下方窗口引出线束。每侧 4 颗沉头螺丝由底盘内侧向外拧入电机后端。",
    "合拢前检查两侧螺丝头都已沉入，电机线避开接合面。",
    [1, 0.7, 0.48],
  ],
  [
    1,
    "合拢底盘",
    "M3×10 圆柱头 × 5　/　M3 六角螺母 × 5",
    "对齐桅杆、髋轴和龙骨。右半边的五个六角槽放螺母，螺丝从左向右穿过两半底盘。先逐一带上，再交替拧紧。",
    "五个孔分布在桅杆、髋电机周围和龙骨中间。可转到右侧查看螺母槽。",
    [0.45, 1, 0.28],
  ],
  [
    1,
    "安装 IMU",
    "DM-IMU-L1　/　M2.5×6 盘头 × 4",
    "USB-C 口朝前，插好线再把 IMU 放在隔板上。四颗螺丝从隔板下方往上拧入 IMU 自带螺纹。",
    "接头从隔板前方伸出，留出上绕空间。用下方视角核对四颗螺丝。",
    [0.7, 1, -0.86],
  ],
  [
    2,
    "安装 U 轴连杆",
    "铜螺母 × 2　/　台阶螺丝 × 2　/　垫片 × 2",
    "各在连杆 C 端大孔一侧预埋一枚铜螺母，朝外放置。另一端通孔套在 U 轴凸台上，再装 M4 尼龙垫片和 D4×8 台阶螺丝。",
    "先装连杆，再装大腿。拧紧后连杆应能自由转动。",
    [-0.57, 1, 0.48],
  ],
  [
    2,
    "安装大腿",
    "铜螺母 × 2　/　M3×8 圆柱头 × 12",
    "从沉孔所在面，在大腿 K 端各预埋一枚铜螺母。将大腿对准髋电机输出盘，每侧用 6 颗圆柱头螺丝固定。",
    "六个安装孔都不放铜螺母。大腿 K 端和连杆 C 端的铜螺母开口都朝外。",
    [0.37, 1, 0.29],
  ],
  [
    3,
    "轮电机与小腿",
    "H3510 × 2　/　M3×10 圆柱头 × 8",
    "在桌面单独组装左右轮组。固定面的止口对准小腿圆槽，接线口朝膝盖。每侧 4 颗圆柱头螺丝从小腿内侧向外拧。",
    "两侧轮组此时仍与大腿分开，先检查电机线是否擦到转子。",
    [0.9, 0.7, 0.3],
  ],
  [
    3,
    "轮毂与轮胎",
    "M3×8 沉头 × 12　/　TPU 轮胎 × 2",
    "轮毂杯口朝内套住转子。每个轮毂用 6 颗沉头螺丝拧入转子端面，再装轮胎，靠住外侧挡边。",
    "轮胎沿周向均匀贴合，转动时不蹭小腿或线束。",
    [0.75, 1, 0.28],
  ],
  [
    3,
    "接合 K、C 两轴",
    "D4×8 台阶螺丝 × 4",
    "将左右轮组靠向大腿和连杆。小腿上端的两个通孔分别对准 K 轴和 C 轴，从外侧拧进对应的铜螺母。",
    "小腿不埋铜螺母。两侧各有 U、K、C 三根轴，只有 U 轴使用尼龙垫片。",
    [-0.37, 1, 0.22],
  ],
  [
    4,
    "固定电池",
    "6S 850 mAh　/　15 mm 绑带",
    "先拔下电池 XT30。把电池放在后侧托座上，将绑带穿过两侧槽口，绕过电池后拉紧。",
    "电池线和连接器从后壳开口引出。合壳后要能从外面直接拔下 XT30。",
    [-0.9, 1, 0.54],
  ],
  [
    4,
    "叠放电机转接板",
    "28 × 19 mm 转接板 × 4",
    "桅杆两侧各叠两块，同侧接口朝向一致。面向小车前进方向，左侧黄色 XT30 朝后，右侧朝前。黑色线口接电机。",
    "内外层按走线方便安排。先试插再固定，给相邻的插头和线束留出空间。",
    [0.65, 1, 0.66],
  ],
  [
    4,
    "安装托板底面的两块板",
    "小降压板　/　USB2CAN　/　M3×8 沉头 × 4",
    "从电池一侧往上看。左后方是小降压板，长边横放，带 4R7 电感的一面朝下。右侧是 USB2CAN。先把两块板固定在托板底面。",
    "两块板都要避开桅杆和螺孔。托板落到桅杆上后，从顶面拧紧四颗沉头螺丝，再装 K1。",
    [-1, 0.18, -0.38],
  ],
  [
    4,
    "安装 K1 主板",
    "MUSE Pi Pro　/　M2.5×6 盘头 × 4",
    "对齐四个支柱，主板垂直落下。USB-A 接口朝左，检查插口与支柱的净空，再将盘头螺丝拧入底孔。",
    "试插前面的 USB-C 供电弯头，出线朝下。左侧两个 USB-A 插头要避开支柱和壳边。",
    [0.7, 1, 0.88],
  ],
  [
    5,
    "轮电机走线",
    "蓝线 · 轮电机至转接板",
    "沿小腿后缘向上，绕膝轴转入大腿内侧，髋部留出余量。图中以内层板为例，左轮线绕到板组前端，右轮线接后端。",
    "断电活动双腿，检查轮胎、膝轴和壳边。下一步点「髋电机线」→「四束同看」，核对四束线的位置。",
    [-0.64, 1, 0.24],
  ],
  [5, "核对电源与信号线", "拔下电池 XT30，点选下方五路逐一核对。", "", "", [0.7, 1, 0.25]],
  [
    6,
    "准备前壳",
    "M3×4 铜螺母 × 2　/　黑眼盖 × 2　/　小嘴 × 1",
    "从前壳接缝面把两枚铜螺母压入鸡冠，端面齐平。冷却后用可移除薄双面胶装上眼盖和小嘴。",
    "骨架 14 枚加鸡冠 2 枚，共 16 枚。两翼无需铜螺母。",
    [0.74, 1, 0.48],
  ],
  [
    6,
    "后壳与定位片",
    "黄色后壳　/　12 × 10 × 3 mm 定位片 × 2",
    "将电池 XT30 和平衡线穿过后口。收好天线和扎带余尾，避开壳缝。后壳向前推入，左右翼槽各插入一片定位片。",
    "定位片不拧螺丝。留约 6 mm 露在外面，两片都对齐再合前壳。",
    [0.58, 1, 0.4],
  ],
  [
    6,
    "合上前壳",
    "M3×8 半圆头 × 4　/　后底 A、前底 B",
    "对准两翼定位片，将前壳向后推到接缝贴合。左侧 USB 从跨缝窗口伸出。后底 A 组朝前上方，前底 B 组朝后上方，各带入两颗。",
    "先拧一两圈。接缝有阻力就退出，检查支撑残留、定位片和线束。",
    [0.48, 1, -1.4],
  ],
  [
    6,
    "锁紧鸡冠",
    "M3×8 半圆头 × 2　/　鸡冠 C",
    "从鸡冠背面朝嘴的方向拧入 C 组两颗。六颗螺丝都能顺畅起牙后，再交替拧紧。",
    "确认两翼合缝、能从后口直接拔下 XT30、线束不受压。断电手动检查两腿和车轮的全行程，再按上机说明标定。",
    [-1.3, 1, 0.95],
  ],
];
const digits = (n) => String(n).padStart(2, "0");
const V = (x = 0, y = 0, z = 0) => new T.Vector3(x, y, z);
const clamp = (v) => Math.max(0, Math.min(1, v));
function ease(v) {
  const x = clamp(v);
  return x * x * (3 - 2 * x);
}
let step = 0,
  t = 0.68,
  playing = false,
  continuous = false,
  hide = false,
  ghost = false,
  showFix = true,
  underside = false;
let renderer,
  camera,
  orbit,
  ready = false,
  dirty = true,
  last = 0,
  hold = 0,
  chosen;
let circuitIndex = 0,
  labelsOn = true;
let hipIndex = 0;
function wiring() {
  if (step !== 15) return null;
  const circuit = circuits[circuitIndex];
  return circuit.hip ? hipViews[hipIndex] : circuit;
}
const scene = new T.Scene(),
  stage = $("stage"),
  canvas = $("canvas"),
  items = [];
const plane = new T.Plane(V(0, 1, 0), 0);
const ray = new T.Raycaster();
const fixed = new T.Group();
fixed.rotation.x = -Math.PI / 2;
scene.add(fixed);
const mat = (color, metal = false) =>
  new T.MeshStandardMaterial({
    color: "#" + color,
    metalness: metal ? 0.24 : 0.04,
    roughness: metal ? 0.39 : 0.62,
    side: T.DoubleSide,
  });
function add(mesh, name, at, enter, spread, opts = {}) {
  fixed.add(mesh);
  const item = {
    mesh,
    name,
    at,
    enter: V(...enter),
    spread: V(...spread),
    base: mesh.position.clone(),
    rotation: mesh.quaternion.clone(),
    ...opts,
  };
  items.push(item);
  mesh.traverse((m) => {
    if (m.isMesh) m.userData.item = item;
  });
}
function decode(s, Type) {
  const str = atob(s),
    a = new Uint8Array(str.length);
  for (let i = 0; i < a.length; i++) a[i] = str.charCodeAt(i);
  return new Type(a.buffer);
}
function makeMesh([id, color, lo, dim, p, n, i]) {
  const pos = decode(p, Uint16Array),
    points = new Float32Array(pos.length);
  for (let j = 0; j < pos.length; j++) points[j] = lo[j % 3] + (pos[j] * dim[j % 3]) / 65535;
  const g = new T.BufferGeometry();
  g.setAttribute("position", new T.BufferAttribute(points, 3));
  g.setAttribute("normal", new T.BufferAttribute(decode(n, Int8Array), 3, true));
  g.setIndex(new T.BufferAttribute(decode(i, Uint16Array), 1));
  if (id === "head_tray") return new T.Mesh(g, mat("373C46"));
  if (id === "battery_6s850") return new T.Mesh(g, mat("969EA9", true));
  if (id === "usb_can") return new T.Mesh(g, mat("487BC2"));
  const light = /^(thigh|calf|link|hub|chassis|washer)/.test(id);
  return new T.Mesh(g, mat(light ? "D2DADE" : id.startsWith("key_") ? "FFD146" : color));
}
// The underside of the tray is visible from the battery side. Model the
// component face for identification only, without inferring a pad pinout.
function converter([x0, x1, y0, y1, z0, z1]) {
  const g = new T.Group();
  g.position.set((x0 + x1) / 2, (y0 + y1) / 2, z1);
  const metal = mat("C8CCD3", true);
  function block(w, l, h, y, z, material, x = 0) {
    const m = new T.Mesh(new T.BoxGeometry(w, l, h), material);
    m.position.set(x, y, z - h / 2);
    g.add(m);
  }
  block(x1 - x0, y1 - y0, 1.2, 0, 0, mat("252933"));
  block(7, 7, z1 - z0 - 1.2, -2.6, -1.2, mat("B7BBC1", true));
  block(4, 4.6, 1.6, 3.9, -1.2, mat("191B20"));
  for (const sign of [-1, 1]) {
    for (const y of [-7.6, 7.6]) block(2, 2, 0.45, y, -1.2, metal, sign * 4.55);
    for (const y of [2.25, 3.35, 4.45, 5.55]) block(1, 0.54, 0.5, y, -1.2, metal, sign * 2.5);
  }
  const label = document.createElement("canvas");
  label.width = label.height = 128;
  const ctx = label.getContext("2d");
  ctx.fillStyle = "#202127";
  ctx.font = "bold 46px sans-serif";
  ctx.textAlign = "center";
  ctx.fillText("4R7", 64, 80);
  const ink = mat("202127");
  ink.map = new T.CanvasTexture(label);
  ink.alphaTest = 0.32;
  const mark = new T.Mesh(new T.PlaneGeometry(6.8, 6.8), ink);
  mark.rotation.set(Math.PI, 0, Math.PI / 2);
  mark.position.set(0, -2.6, z0 - z1 - 0.02);
  g.add(mark);
  return g;
}
// Short, local install moves are independent of the overview's exploded layout.
function populate() {
  for (const row of PARTS.meshes) {
    const id = row[0],
      mesh = makeMesh(row);
    const side = /_r$/i.test(id) ? -1 : 1,
      suffix = side > 0 ? "左" : "右";
    const y = (d) => [0, side * d, 0],
      Z = (d) => [0, 0, d],
      X = (d) => [d, 0, 0];
    const rear = X(-226),
      front = X(215);
    const record = {
      chassis: ["底盘", 1, y(0), y(24)],
      j3507: ["J3507 髋电机", 2, y(42), y(57)],
      j3507_plug: ["髋电机插头", 2, y(42), y(57)],
      imu_dm_l1: ["DM-IMU-L1", 4, X(60), [54, 0, -49]],
      usb_c_imu_plug: ["IMU 信号插头", 4, X(60), [54, 0, -49]],
      link: ["连杆", 5, y(31), [0, side * 79, 31]],
      washer_u: ["U 轴 · M4 尼龙垫片", 5, y(46), [0, side * 93, 31], 0.36],
      pin_u: ["U 轴 · D4×8 台阶螺丝", 5, y(65), [0, side * 107, 31], 0.56],
      thigh: ["大腿", 6, y(39), y(91)],
      calf: ["小腿", 7, y(0), [0, side * 128, -21]],
      h3510_stator: ["H3510 轮电机 · 定子", 7, y(42), [0, side * 166, -21]],
      h3510_rotor: ["H3510 轮电机 · 转子", 7, y(42), [0, side * 166, -21]],
      h3510_plug: ["轮电机插头", 7, y(42), [0, side * 166, -21]],
      hub: ["轮毂", 8, y(40), [0, side * 201, -21]],
      tyre: ["TPU 轮胎", 8, y(82), [0, side * 227, -21], 0.58],
      pin_k: ["K 轴 · D4×8 台阶螺丝", 9, y(96), [0, side * 157, -21], 0.54],
      pin_c: ["C 轴 · D4×8 台阶螺丝", 9, y(96), [0, side * 157, -21], 0.54],
      battery_6s850: ["6S 电池", 10, X(-52), X(-69)],
      battery_strap: ["电池绑带", 10, X(-52), X(-69)],
      head_tray: ["头部托板", 12, Z(49), Z(51)],
      usb_can: ["USB2CAN", 12, Z(49), Z(51)],
      k1_muse_pi_pro: ["K1 主板", 13, Z(57), Z(99)],
      rear: ["后壳与尾巴", 17, rear, rear],
      key: ["翼内定位片", 17, X(46), X(-131), 0.64],
      front: ["前壳与鸡冠", 16, X(0), front],
      eye: ["眼盖", 16, [30, side * 12, 9], [255, side * 13, 9], 0.35],
      beak: ["小嘴", 16, X(39), X(259), 0.35],
    };
    if (/^(bolt|insert)_/.test(id)) {
      const [type, key] = id.split("_"),
        group = key[0];
      const [p, a] = PARTS.axes[key],
        normal = V(...a);
      const isBolt = type === "bolt",
        crown = group === "C";
      const at = isBolt ? (crown ? 19 : 18) : crown ? 16 : 1;
      const out = (d) => normal.clone().multiplyScalar(-d);
      const drift = isBolt
        ? crown
          ? [-226, 0, 0]
          : group === "A"
            ? [-30, 0, 0]
            : [30, 0, 0]
        : crown
          ? front
          : [0, Math.sign(p[1]) * 24, 0];
      const name = isBolt ? group + " 组 · M3×8 半圆头" : (crown ? "鸡冠" : "龙骨") + " · M3×4 铜螺母";
      add(
        mesh,
        name,
        at,
        out(isBolt ? 38 : 16).toArray(),
        out(isBolt ? 46 : 13)
          .add(V(...drift))
          .toArray(),
        {
          fix: true,
          id,
          shell: isBolt || crown,
          front: !isBolt && crown,
          side: Math.sign(p[1]),
          delay: at === 18 ? 0.6 : 0.08,
          axis: isBolt ? normal : null,
          pivot: V(...p),
        },
      );
      continue;
    }
    const k = id.replace(/_[lr]$/i, "");
    if (!record[k]) throw Error("No assembly stage for " + id);
    const [name, at, enter, spread, delay = 0] = record[k];
    const opt = { id, side, delay, fix: /^(pin|washer)/.test(k), shell: at >= 16, front: at === 16 };
    if (k.startsWith("pin_")) {
      mesh.geometry.computeBoundingBox();
      opt.axis = V(0, -side, 0);
      opt.pivot = mesh.geometry.boundingBox.getCenter(V());
    }
    add(mesh, (k !== id ? suffix + " · " : "") + name, at, enter, spread, opt);
  }
  for (const f of PARTS.hardware) {
    const sign = Math.sign(f.pos[1]),
      axis = V(...f.axis),
      step = f.step;
    const nut = f.kind === "nut",
      brass = f.kind === "insert",
      bolt = !nut && !brass;
    const mesh = new T.Group();
    const metal = mat(brass ? "E8A539" : nut ? "8093A3" : "6896AF", true);
    // Coordinates along the fastener axis, with its top face at zero.
    function cylinder(r0, r1, start, end, segments = 18) {
      const m = new T.Mesh(new T.CylinderGeometry(r1, r0, end - start, segments), metal);
      m.rotation.x = Math.PI / 2;
      m.position.z = (start + end) / 2;
      mesh.add(m);
    }
    if (bolt) {
      const [d, h] = f.head,
        countersunk = f.kind === "csk";
      cylinder(d / 2, countersunk ? f.d / 2 : d / 2, 0, h);
      cylinder(f.d / 2, f.d / 2, h, f.length + (countersunk ? 0 : h));
      const hex = new T.Mesh(new T.CircleGeometry(d * 0.23, 6), mat("182A36"));
      hex.position.z = -0.025;
      mesh.add(hex);
    } else {
      const path = new T.Shape(),
        r = nut ? 5.5 / Math.sqrt(3) : 2.02;
      if (nut)
        for (let i = 0; i <= 6; i++) {
          const theta = (i * Math.PI) / 3;
          path[i ? "lineTo" : "moveTo"](r * Math.cos(theta), r * Math.sin(theta));
        }
      else path.absarc(0, 0, r, 0, Math.PI * 2, false);
      const hole = new T.Path();
      hole.absarc(0, 0, 1.5, 0, Math.PI * 2, true);
      path.holes.push(hole);
      mesh.add(new T.Mesh(new T.ExtrudeGeometry(path, { depth: nut ? 2.4 : 4, bevelEnabled: false }), metal));
    }
    mesh.position.fromArray(f.pos);
    mesh.quaternion.setFromUnitVectors(V(0, 0, 1), axis);
    const lead = axis.clone().multiplyScalar(nut ? 72 : brass ? -17 : step === 3 ? -79 : -26);
    const offsets = {
      1: [0, 24, 0],
      2: [0, 57, 0],
      3: [0, 24, 0],
      4: [54, 0, -49],
      5: [0, 79, 31],
      6: [0, 91, 0],
      7: [0, 128, -21],
      8: [0, 201, -21],
      12: [0, 0, 51],
      13: [0, 0, 99],
    };
    const drift = V(...offsets[step]);
    drift.y *= sign;
    drift.addScaledVector(axis, nut ? 16 : brass ? -14 : -27);
    add(mesh, (sign === 1 ? "左" : "右") + " · " + f.name, step, lead.toArray(), drift.toArray(), {
      side: sign,
      fix: true,
      axis: bolt ? axis : null,
      delay: brass ? 0.02 : nut ? 0.42 : 0.54,
      brass,
    });
  }
  for (const { sign, layer, boxes } of PARTS.boards) {
    const g = new T.Group();
    boxes.forEach(([x, X, y, Y, z, Z], j) => {
      const m = new T.Mesh(
        new T.BoxGeometry(X - x, Y - y, Z - z),
        mat([layer ? "414955" : "537BA1", "FAA81B", "222329"][j]),
      );
      m.position.set((x + X) / 2, (y + Y) / 2, (z + Z) / 2);
      g.add(m);
    });
    add(
      g,
      (sign > 0 ? "左侧" : "右侧") + (layer ? " · 外层转接板" : " · 内层转接板"),
      11,
      [0, sign * (48 + layer * 28), 0],
      [0, sign * (40 + layer * 34), 0],
      { id: "board_" + (sign === 1 ? "l" : "r") + (layer ? "_outer" : "_inner"), delay: layer * 0.42 },
    );
  }
  add(converter(PARTS.buck), "K1 小降压板 · 外形示意", 12, [0, 0, 49], [0, 0, 51], { id: "buck" });
  function cable(id, name, line, at) {
    const color = cableColors[id];
    const points = line.map((p) => V(...p));
    const curve = new T.CatmullRomCurve3(points);
    const geometry = new T.TubeGeometry(curve, Math.max(220, points.length), PARTS.cableRadius, 8, false);
    const m = new T.Mesh(geometry, mat(color.slice(1)));
    add(m, name, at, [], [], { id, wire: true, start: line[0], end: line.at(-1) });
  }
  cable("wheel_l", "左轮电机线 · 站立姿态", PARTS.wires[0], 14);
  cable("wheel_r", "右轮电机线 · 站立姿态", PARTS.wires[1], 14);
  cable("hip_l", "左髋电机线 · 前端线口", PARTS.hips.left, 15);
  cable("hip_r", "右髋电机线 · 后端线口", PARTS.hips.right, 15);
}
// The two chassis halves are joined after the motors. Complete the wheel
// subassemblies away from the legs, then put the K and C shoulder screws in.
function position(item, s, v) {
  const { mesh, at, side, delay = 0 } = item;
  mesh.visible = (!s || s >= at) && !(hide && item.shell) && (!item.fix || showFix);
  if (underside && at !== 12) mesh.visible = false;
  if (item.wire && !s && v > 0.035) mesh.visible = false;
  if (s === 15) {
    const route = wiring();
    if (item.wire) mesh.visible = route.ids.includes(item.id);
    else if (at >= 5 && at <= 9 && route.key !== "all") mesh.visible = false;
    if ((route.split || route.hip) && at >= 12 && !item.wire) mesh.visible = false;
  }
  if (!mesh.visible) return;

  mesh.position.copy(item.base);
  mesh.quaternion.copy(item.rotation);
  if (!s) {
    mesh.position.addScaledVector(item.spread, v);
  } else {
    let end = !delay && !item.fix ? 0.57 : 1;
    if (at === 8 && !delay) end = 0.4;
    if (at === 8 && item.fix) end = 0.76;
    let left = at === s ? 1 - ease((v - delay) / (end - delay)) : 0;
    // Attach both modules from below, lower the tray with them, then secure it from above.
    if (s === 12 && at === 12) {
      if (!underside) mesh.position.z += 49 * (1 - ease((v - 0.26) / 0.39));
      if (item.fix) left = 1 - ease((v - 0.65) / 0.35);
      else {
        left = 0;
        if (item.id !== "head_tray") mesh.position.z -= 23 * (1 - ease(v / 0.26));
      }
    }
    if (item.brass && at === s && at >= 5) left = 1 - ease(v / 0.22);
    if (at === s && (at === 5 || at === 6) && (!item.fix || item.brass)) {
      const carry = (at === 5 ? 31 : 39) * side * (1 - ease((v - 0.22) / 0.35));
      mesh.position.y += carry;
      if (!item.brass) left = 0;
    }
    mesh.position.addScaledVector(item.enter, left);
    if (at <= 2) mesh.position.y += side * 54 * (s < 3 ? 1 : s === 3 ? 1 - ease(v / 0.48) : 0);
    if (at === 7 || at === 8) mesh.position.y += side * 68 * (s < 9 ? 1 : s === 9 ? 1 - ease(v / 0.48) : 0);
    if (item.front) mesh.position.x += 155 * (s < 18 ? 1 : s === 18 ? 1 - ease(v / 0.57) : 0);
    if (item.axis && left > 0 && left < 1) {
      const rot = new T.Quaternion().setFromAxisAngle(item.axis, (1 - left) * Math.PI * 6);
      mesh.quaternion.premultiply(rot);
      if (item.pivot) mesh.position.add(item.pivot).sub(item.pivot.clone().applyQuaternion(rot));
    }
  }
  if (item.wire) {
    const phase = at === s || s === 15 ? ease(v) : 1;
    const g = mesh.geometry;
    const stride = g.parameters.radialSegments * 6;
    g.setDrawRange(0, Math.floor(phase * g.parameters.tubularSegments) * stride);
  }
}
function highlighted(item) {
  return wiring()?.ids.some((id) => id === item.id || (id === "board" && item.id?.startsWith("board_")));
}
function materialState() {
  for (const item of items) {
    const dimPart =
      item !== chosen &&
      (wiring()
        ? !highlighted(item)
        : ghost && !item.fix && !item.wire && (!step ? item.shell : item.at !== step));
    item.mesh.traverse((m) => {
      if (!m.isMesh) return;
      const a = m.material;
      // The power plugs can obscure the rear SH1.0 socket in a side view.
      const powerPlug = item.id?.startsWith("board_") && item.mesh.children[1] === m;
      const faded = dimPart || (item !== chosen && !!wiring()?.hip && powerPlug);
      // Draw the selected bundle above the transparent chassis but keep
      // depth testing against the solid plugs and other wires.
      const trace = item.wire && wiring()?.hip;
      a.transparent = faded || !!trace;
      m.renderOrder = trace ? 1 : 0;
      const dim = wiring()?.hip ? 0.095 : 0.18;
      a.opacity = faded ? (wiring() ? (ghost ? 0.036 : dim) : 0.135) : 1;
      a.depthWrite = !faded;
      a.emissive.setHex(item === chosen ? 0x4a5c08 : 0);
      if (item.wire && item !== chosen) a.emissive.copy(a.color).multiplyScalar(0.36);
    });
  }
  dirty = true;
}
function choose(item) {
  chosen = item;
  $("label").textContent = !ready
    ? "WebGL 不可用，可按章节阅读安装步骤"
    : item
      ? item.name
      : "拖动旋转 · 滚轮或双指缩放 · 点选零件";
  $("pick").classList.toggle("active", !!item);
  materialState();
}
function place() {
  $("slider").value = Math.round(t * 1000);
  $("slider").style.setProperty("--progress", t * 100 + "%");
  $("percent").textContent = Math.round(t * 100) + "%";
  for (const item of items) position(item, step, t);
  dirty = true;
}
function cut() {
  const a = $("cut").value,
    v = Number($("clip").value) / 100;
  $("clip").hidden = !a;
  if (!ready) return;
  // Planes are in Three.js world coordinates (robot x, z, -y).
  if (a) {
    const n = { x: V(-1, 0, 0), y: V(0, 0, 1), z: V(0, -1, 0) }[a];
    plane.set(n, v * { x: 330, y: 342, z: 256 }[a]);
  }
  renderer.clippingPlanes = a ? [plane] : [];
  dirty = true;
}
function fit(keepView = false) {
  if (!ready) return;
  const w = stage.clientWidth,
    h = stage.clientHeight;
  renderer.setSize(w, h, false);
  const [x, y, z] = underside ? [-0.22, 0, -1] : wiring()?.view || steps[step][5];
  const view = keepView ? camera.position.clone().sub(orbit.target).normalize() : V(x, z, -y).normalize();
  const right = V()
      .crossVectors(V(0, 1, 0), view)
      .normalize(),
    up = V().crossVectors(view, right);
  const bounds = new T.Box3();
  // Frame both endpoints, so the model stays still while scrubbing.
  // Use the midpoint for the overview, then widen it with the slider.
  for (const fraction of step ? [0, 1] : [Math.max(0.06, t)]) {
    for (const item of items) {
      position(item, step, fraction);
      if (!item.mesh.visible) continue;
      // Keep the underside legible as the two small modules meet the tray.
      if (step === 12 && item.at !== 12) continue;
      const frameWheel = wiring()?.key === "all" && item.id?.startsWith("tyre_");
      if ((wiring()?.power || wiring()?.hip) && !highlighted(item) && !frameWheel) continue;
      const part = new T.Box3().setFromObject(item.mesh);
      for (let k = 0; k < 8; k++) {
        const p = V(
          k & 1 ? part.max.x : part.min.x,
          k & 2 ? part.max.y : part.min.y,
          k & 4 ? part.max.z : part.min.z,
        );
        bounds.expandByPoint(V(right.dot(p), up.dot(p), view.dot(p)));
      }
    }
  }
  const size = bounds.getSize(V()),
    center = bounds.getCenter(V());
  const target = V()
    .addScaledVector(right, center.x)
    .addScaledVector(up, center.y)
    .addScaledVector(view, center.z);
  const unit = Math.max(
    size.x / (w * (wiring() ? 0.57 : labelsOn ? 0.8 : 0.92)),
    size.y / (h * (wiring()?.hip ? 0.76 : wiring() ? 0.9 : 0.84)),
  );
  const hw = (w * unit) / 2,
    hh = (h * unit) / 2;
  camera.left = -hw;
  camera.right = hw;
  camera.top = hh;
  camera.bottom = -hh;
  if (!keepView) camera.zoom = 1;
  camera.position.copy(target).addScaledVector(view, 1600);
  camera.updateProjectionMatrix();
  orbit.target.copy(target);
  orbit.update();
  place();
}
function anchor(id, point) {
  const item = items.find(
    (i) => i.mesh.visible && (i.id === id || (id === "board" && i.id?.startsWith("board_"))),
  );
  if (!item) return null;
  if (item.wire && (point === "start" || point === "end")) point = item[point];
  const target = point === "xt" ? item.mesh.children[1] : item.mesh;
  const p = Array.isArray(point)
    ? V(...point).applyMatrix4(item.mesh.matrixWorld)
    : new T.Box3().setFromObject(target).getCenter(V());
  if (renderer.clippingPlanes.length && plane.distanceToPoint(p) < 0) return null;
  p.project(camera);
  if (Math.abs(p.x) > 1 || Math.abs(p.y) > 1) return null;
  return [(p.x + 1) * stage.clientWidth * 0.5, (1 - p.y) * stage.clientHeight * 0.5];
}
function init() {
  renderer = new T.WebGLRenderer({ canvas, alpha: true, antialias: true });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  camera = new T.OrthographicCamera(-1, 1, 1, -1, 0.1, 4000);
  orbit = new OrbitControls(camera, canvas);
  orbit.minZoom = 0.32;
  orbit.maxZoom = 12;
  orbit.addEventListener("change", () => (dirty = true));
  orbit.addEventListener("start", () => pause());
  scene.add(new T.HemisphereLight(0xfffefa, 0xe5eaff, 1.52));
  for (const [x, y, z, value] of [
    [4, 7, 3, 1.83],
    [-3, 2, -4, 1.1],
    [-2, -5, 3, 0.83],
  ]) {
    const light = new T.DirectionalLight(0xffffff, value);
    light.position.set(x, y, z);
    scene.add(light);
  }
  populate();
  fixed.updateMatrixWorld();
  ready = true;
  new ResizeObserver(() => fit(true)).observe(stage);
  let down;
  canvas.addEventListener("pointerdown", (e) => (down = [e.clientX, e.clientY]));
  canvas.addEventListener("pointerup", (e) => {
    if (!down || Math.hypot(e.clientX - down[0], e.clientY - down[1]) > 5) return;
    const b = canvas.getBoundingClientRect();
    ray.setFromCamera(
      { x: (2 * (e.clientX - b.left)) / b.width - 1, y: 1 - (2 * (e.clientY - b.top)) / b.height },
      camera,
    );
    const hits = ray
      .intersectObjects(
        items.filter((i) => i.mesh.visible).map((i) => i.mesh),
        true,
      )
      .filter((h) => !renderer.clippingPlanes.length || plane.distanceToPoint(h.point) >= 0);
    const hit = hits.find((h) => h.object.material.opacity === 1) || hits[0];
    const item = hit?.object.userData.item;
    choose(item === chosen ? null : item);
  });
}
function button(parent, label, fn) {
  const b = document.createElement("button");
  b.innerHTML = label;
  b.onclick = fn;
  $(parent).append(b);
  return b;
}
const tabs = chapters.map((name, i) =>
  button("chapters", (i ? "<b>" + digits(i) + "</b>" : "") + name, () =>
    go(steps.findIndex((s) => s[0] === i)),
  ),
);
steps.forEach((s, i) => $("jump").add(new Option(i ? digits(i) + "　" + s[1] : s[1], i)));
function pressed(b, v) {
  b.setAttribute("aria-pressed", String(v));
}
function refresh() {
  const [c, title, supply, text, tip] = steps[step];
  tabs.forEach((b, i) => pressed(b, i === c));
  const nav = $("chapters"),
    b = tabs[c];
  if (
    b.offsetLeft < nav.scrollLeft + nav.offsetLeft ||
    b.offsetLeft + b.offsetWidth > nav.offsetLeft + nav.scrollLeft + nav.clientWidth
  )
    nav.scrollLeft = b.offsetLeft - nav.offsetLeft - 8;
  $("index").textContent = step ? "STEP " + digits(step) + " / " + (steps.length - 1) : "OVERVIEW";
  $("jump").value = step;
  $("orient").textContent = wiring()
    ? digits(circuitIndex + 1) + " / 05　" + wiring().name
    : step
      ? chapters[c] + "　/　" + title
      : "整机分解";
  $("list").hidden = !!wiring();
  $("paths").hidden = $("pathSummary").hidden = !wiring();
  if (wiring()) {
    routeButtons.forEach((b, i) => pressed(b, i === circuitIndex));
    $("hipViews").hidden = !wiring().hip || !ready;
    $("pathNote").hidden = !!wiring().hip;
    hipButtons.forEach((b, i) => pressed(b, i === hipIndex));
    $("chain").innerHTML = wiring()
      .chain.map((v, i) => (i === 1 ? "<b>" + v + "</b>" : v))
      .join("<i>→</i>");
  }
  $("title").textContent = title;
  $("supply").textContent = supply;
  $("text").textContent = wiring()?.task || text;
  $("tipTitle").textContent = step ? "安装检查" : "装配顺序";
  $("tip").textContent = wiring()?.check || tip;
  $("start").textContent = wiring()
    ? "从这一路连续播放"
    : !step
      ? "从底盘开始装配"
      : step === steps.length - 1
        ? "返回整机"
        : "从这一步连续播放";
  $("back").disabled = !step;
  $("forward").textContent = step === steps.length - 1 ? "整机" : "下一步";
  $("list").replaceChildren();
  $("list").classList.toggle("overview", !step);
  (step ? steps : chapters).forEach((s, i) => {
    if (!i || (step && s[0] !== c)) return;
    const target = step ? i : steps.findIndex((a) => a[0] === i);
    const label = step ? s[1] : s;
    const el = button(
      "list",
      "<span><span class=num>" +
        digits(i) +
        "</span>" +
        label +
        "</span><i>" +
        (step === i ? "●" : "↗") +
        "</i>",
      () => go(target),
    );
    pressed(el, step === i);
  });
  $("shell").textContent = hide ? "显示外壳" : "隐藏外壳";
  $("shell").disabled = step > 0 && step < 16;
  $("shell").hidden = step === 12;
  $("underside").hidden = step !== 12;
  pressed($("underside"), underside);
  pressed($("labels"), labelsOn);
  pressed($("ghost"), ghost);
  pressed($("fix"), showFix);
  displayPlay();
}
const routeButtons = circuits.map((r, i) =>
  button("paths", "<b>" + digits(i + 1) + "</b>" + r.name + "<small>" + r.port + "</small>", () =>
    go(15, false, 0, i),
  ),
);
const hipButtons = hipViews.map((r, i) => {
  const b = button("hipViews", r.label, () => go(15, false, 1, circuitIndex, i));
  if (r.key === "left" || r.key === "right") {
    b.dataset.ink = r.key;
    b.style.setProperty("--wire", cableColors[r.ids[0]]);
  }
  return b;
});
function displayPlay() {
  const icon = playing ? "M5 4h5v16H5zm9 0h5v16h-5z" : "M6 3v18l15-9Z";
  const text = playing
    ? "暂停"
    : !step
      ? t === 0
        ? "分解整机"
        : "合为整机"
      : (t >= 1 ? "重播" : "播放") + (wiring() ? "本路" : "本步");
  $("play").innerHTML = '<svg viewBox="0 0 24 24" aria-hidden="true"><path d="' + icon + '"/></svg>' + text;
}
function pause() {
  playing = false;
  continuous = false;
  hold = 0;
  displayPlay();
}
function go(i, autoplay = false, progress = i ? 0 : 0.68, line = 0, hip = 0) {
  pause();
  step = i;
  underside = false;
  circuitIndex = line;
  hipIndex = hip;
  t = progress;
  hide = false;
  ghost = i === 14;
  showFix = i !== 15 && i !== 14;
  $("cut").value = "";
  $("clip").value = 0;
  cut();
  choose(null);
  refresh();
  fit();
  if (!ready) {
    $("poster").hidden = !!wiring()?.hip;
    $("hipPoster").hidden = !wiring()?.hip;
    $("pick").hidden = !!wiring()?.hip;
    $("orient").hidden = true;
  }
  if (ready && step && progress < 1) {
    playing = true;
    continuous = autoplay;
    displayPlay();
  }
}
$("jump").onchange = (e) => go(Number(e.target.value));
$("back").onclick = () => go(Math.max(0, step - 1));
$("forward").onclick = () => go((step + 1) % steps.length);
$("start").onclick = () =>
  go(
    step === steps.length - 1 ? 0 : step || 1,
    true,
    step === steps.length - 1 ? 0.68 : 0,
    circuitIndex,
    hipIndex,
  );
$("labels").onclick = () => {
  labelsOn = !labelsOn;
  pressed($("labels"), labelsOn);
  fit(true);
};
$("underside").onclick = () => {
  pause();
  underside = !underside;
  $("cut").value = "";
  cut();
  choose(null);
  refresh();
  fit();
};
$("home").onclick = () => {
  pause();
  underside = false;
  refresh();
  choose(null);
  fit();
};
$("shell").onclick = () => {
  hide = !hide;
  choose(null);
  refresh();
  fit();
};
$("fix").onclick = () => {
  showFix = !showFix;
  choose(null);
  refresh();
  place();
};
$("ghost").onclick = () => {
  ghost = !ghost;
  choose(null);
  refresh();
};
$("clip").oninput = cut;
$("cut").onchange = () => {
  $("clip").value = 0;
  choose(null);
  cut();
};
$("slider").oninput = (e) => {
  pause();
  t = Number(e.target.value) / 1000;
  if (!step) fit(true);
  else place();
  displayPlay();
};
let direction = 1;
$("play").onclick = () => {
  if (playing) {
    pause();
    return;
  }
  if (step && t >= 1) t = 0;
  direction = step || t === 0 ? 1 : -1;
  playing = true;
  displayPlay();
};
document.addEventListener("keydown", (e) => {
  if (e.target.matches("input,select,button") || e.altKey || e.metaKey || e.ctrlKey) return;
  if (e.key === "ArrowRight") $("forward").click();
  else if (e.key === "ArrowLeft") $("back").click();
  else if (e.key === " ") {
    e.preventDefault();
    $("play").click();
  }
});
function tick(ms) {
  const dt = Math.min(0.1, (ms - last) * 0.001);
  last = ms;
  if (playing) {
    t = clamp(t + (dt * (step ? 1 : direction)) / (step ? 3.7 : 2.5));
    if (!step) fit(true);
    else place();
    if (step ? t >= 1 : direction > 0 ? t >= 1 : t <= 0) {
      if (continuous && step < steps.length - 1) {
        hold += dt;
        if (hold >= 2.6) {
          if (wiring() && circuitIndex < circuits.length - 1) go(15, true, 0, circuitIndex + 1);
          else go(step + 1, true);
        }
      } else pause();
    }
  }
  if (dirty) {
    renderer.render(scene, camera);
    diagram($("overlay"), wiring()?.pins || landmarks[step], anchor, wiring(), t, labelsOn);
    dirty = false;
  }
  requestAnimationFrame(tick);
}
function openGuide() {
  const hip = hipViews.findIndex((view) => location.hash === "#15-" + view.key);
  if (hip >= 0)
    return go(
      15,
      false,
      0,
      circuits.findIndex((c) => c.hip),
      hip,
    );
  const initial = Number(location.hash.slice(1));
  go(Number.isInteger(initial) && steps[initial] ? initial : 0);
}
window.addEventListener("hashchange", openGuide);
if (canvas.getContext("webgl2", { alpha: true, antialias: true })) {
  init();
  openGuide();
  requestAnimationFrame(tick);
} else {
  canvas.hidden = true;
  document.querySelector(".bar").hidden = true;
  $("slider").hidden = $("play").hidden = $("percent").hidden = $("start").hidden = true;
  openGuide();
}
