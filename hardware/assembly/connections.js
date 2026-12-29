// The endpoints refer to installed components. Curves show connectivity only.
export const circuits = [
  {
    name: "K1 供电",
    port: "USB-C",
    chain: ["6S 电池", "5 V 降压板", "K1 USB-C"],
    task: "从电池一侧看，托板左下方带 4R7 电感的小板给 K1 供电。沿分电线找到输入端，再从 5 V 输出端追到 K1 前方的 USB-C 弯头。",
    check: "先拔下电池 XT30。按模块标识核对输入、输出和极性，不能把 6S 直接接入 K1。图中小板仅示意安装位置。",
    ids: ["battery_6s850", "buck", "k1_muse_pi_pro"],
    view: [-1, -0.74, -0.26],
    power: true,
    pins: [
      ["battery_6s850", "6S 电池", "XT30 分电", "left"],
      ["buck", "小降压板", "6S 输入 · 5 V 输出", "left"],
      ["k1_muse_pi_pro", "K1 主板", "前方 USB-C", "right", [21, -24, 79]],
    ],
  },
  {
    name: "电机供电",
    port: "XT30 × 4",
    chain: ["电池 XT30", "一分四线", "4 块转接板"],
    task: "沿一分四电源线检查四个黄色 XT30，每块转接板接一个。四个分支可以互换，按走线方便分配。",
    check:
      "保持电池断开，核对极性。电机供电不经过 K1 降压板。按安装位置核对电机 ID 并标定电机，电源线无需标定。",
    ids: ["battery_6s850", "board"],
    view: [-0.47, 1, 0.84],
    power: true,
    split: true,
    pins: [
      ["battery_6s850", "6S 电池", "XT30 分电", "right"],
      ["board", "一分四线", "4 个 XT30", "left", [-5, 0, 7]],
    ],
  },
  { name: "髋电机线", port: "SH1.0 · 8P + 3P", hip: true },
  {
    name: "CAN 通信",
    port: "USB2CAN",
    chain: ["4 块转接板", "USB2CAN", "K1 USB-A"],
    task: "核对四块转接板接在同一条 CAN 总线上。找到托板右下方的 USB2CAN，检查它的 USB 线是否接到 K1。",
    check: "逐段核对 CAN-H 和 CAN-L。总线两端的终端电阻由两只 H3510 提供。",
    ids: ["board", "usb_can", "k1_muse_pi_pro"],
    view: [-0.53, -1, 0.18],
    pins: [
      ["board", "4 块转接板", "共用 CAN 总线", "left", [0, -15, 38]],
      ["usb_can", "USB2CAN", "托板右下方", "right"],
      ["k1_muse_pi_pro", "K1 主板", "USB-A 接口", "left", [-26, 45.5, 84]],
    ],
  },
  {
    name: "IMU 数据",
    port: "USB-C → USB-A",
    chain: ["IMU USB-C", "数据线", "K1 USB-A"],
    task: "在底盘隔板上找到 IMU。USB-C 端插在 IMU 前面，线从隔板前方绕上去，另一端接 K1 的 USB-A。",
    check: "把 IMU 数据线的余量收在机身内，避开车轮、连杆和合壳缝。前面的 K1 供电弯头另接降压板。",
    ids: ["imu_dm_l1", "usb_c_imu_plug", "k1_muse_pi_pro"],
    view: [0.4, 1, 0.16],
    pins: [
      ["usb_c_imu_plug", "IMU", "前端 USB-C", "left", [32, 0, -41]],
      ["k1_muse_pi_pro", "K1 主板", "USB-A 接口", "right", [-8.1, 45.5, 84]],
    ],
  },
];

// Hip traces are actual 3D paths. Each label follows a point on the
// corresponding harness, including while the camera is orbiting.
export const cableColors = { hip_l: "#185ACB", hip_r: "#8D39C9", wheel_l: "#138FEC", wheel_r: "#138FEC" };
const leftPins = [
  ["hip_l", "左髋电机", "下方出线", "left", "start"],
  ["hip_l", "左侧转接板", "接前端", "left", "end"],
];
const rightPins = [
  ["hip_r", "右髋电机", "下方出线", "right", "start"],
  ["hip_r", "右侧转接板", "接后端", "right", "end"],
];
const leftIds = ["hip_l", "j3507_plug_l", "board_l_outer"];
const rightIds = ["hip_r", "j3507_plug_r", "board_r_outer"];
const hipCommon = {
  hip: true,
  chain: ["髋电机", "8P + 3P", "同一块转接板"],
  check:
    "图中以髋接外层板、轮接内层板为例。每台电机的两只插头接同一块板。断电活动两条腿，检查连杆与壳缝是否夹线。",
};
export const hipViews = [
  {
    ...hipCommon,
    key: "hip",
    label: "双髋",
    name: "左右髋电机线",
    ids: [...leftIds, ...rightIds],
    pins: [...leftPins, ...rightPins],
    view: [-1.12, 1, 0.24],
    task: "两束线都从 J3507 下方引出。蓝色左髋线沿机身前侧向上接前端，紫色右髋线沿电池右侧向上接后端。点选单侧可看局部走线。",
  },
  {
    ...hipCommon,
    key: "left",
    label: "左髋",
    name: "左髋 · 前端线口",
    ids: leftIds,
    pins: [leftPins[1], [...leftPins[0].slice(0, 3), "right", "start"]],
    view: [0.27, 1, 0.08],
    task: "从左髋电机下方窗口引出线束，绕过套筒前缘，沿机身前侧上行。把 8P 和 3P 插头接到左侧同一块板的前端。",
    check: "避开底盘接合面、IMU 数据线和 K1 供电弯头。左轮线也从前端接入，请给两组插头留出空间。",
  },
  {
    ...hipCommon,
    key: "right",
    label: "右髋",
    name: "右髋 · 后端线口",
    ids: rightIds,
    pins: [rightPins[0], [...rightPins[1].slice(0, 3), "left", "end"]],
    view: [-0.26, -1, 0.08],
    task: "从右髋电机下方窗口出线，向后绕过套筒，沿电池右侧上行。从绑带旁边引到右侧板组后端，8P 和 3P 接同一块板。",
    check: "避开后侧支撑和右轮线，不要把线束压在电池绑带下。断电活动右腿，确认接头不受拉扯。",
  },
  {
    ...hipCommon,
    key: "all",
    label: "四束同看",
    name: "四台电机走线",
    chain: ["两髋 + 两轮", "4 束线", "4 块转接板"],
    ids: [...leftIds, ...rightIds, "wheel_l", "wheel_r", "board_l_inner", "board_r_inner"],
    view: [-1.1, 1, 0.26],
    pins: [
      leftPins[1],
      rightPins[1],
      ["wheel_l", "左轮电机", "绕膝上行", "left", "start"],
      ["wheel_r", "右轮电机", "绕膝上行", "right", "start"],
    ],
    task: "深蓝和紫色是两条髋电机线，浅蓝是两条轮电机线。髋线留在机身上，轮线经过活动关节。转动模型，核对两侧线束在板组附近的间距。",
    check: "每台电机的 8P 和 3P 线合并为一束。模型按站立姿态示意，合壳前检查轮线的活动余量，确认髋线没有被拖动。",
  },
];

// Label a few landmarks per operation. The renderer follows each part while it moves.
export const landmarks = {
  0: [
    ["front", "前壳", "眼盖与小嘴", "left"],
    ["rear", "后壳", "尾巴与出线口", "right"],
    ["k1_muse_pi_pro", "K1 主板", "", "right"],
  ],
  1: [
    ["chassis_l", "左底盘", "预埋 5 枚", "right"],
    ["chassis_r", "右底盘", "预埋 5 枚", "left"],
  ],
  2: [
    ["j3507_l", "髋电机", "插头朝下", "right"],
    ["chassis_r", "底盘内侧", "沉头螺丝 × 4", "left"],
  ],
  3: [
    ["chassis_l", "左半边", "螺丝穿入", "right"],
    ["chassis_r", "右半边", "装六角螺母", "left"],
  ],
  4: [
    ["imu_dm_l1", "IMU", "从下向上固定", "right"],
    ["usb_c_imu_plug", "USB-C", "朝前", "left"],
  ],
  5: [
    ["link_l", "连杆", "C 端带螺母", "left"],
    ["washer_u_l", "U 轴垫片", "厚 1.5 mm", "right"],
  ],
  6: [
    ["thigh_l", "左大腿", "6 颗圆柱头", "right"],
    ["j3507_l", "输出盘", "对准六孔", "left"],
  ],
  7: [
    ["h3510_stator_l", "轮电机", "固定面朝内", "right"],
    ["calf_l", "小腿", "插口朝膝盖", "left"],
  ],
  8: [
    ["hub_l", "轮毂", "6 颗沉头", "left"],
    ["tyre_l", "轮胎", "TPU", "right"],
  ],
  9: [
    ["pin_k_l", "K 轴", "连接大腿", "left"],
    ["pin_c_l", "C 轴", "连接连杆", "right"],
  ],
  10: [
    ["battery_6s850", "6S 电池", "后侧托座", "right"],
    ["battery_strap", "魔术贴绑带", "穿过两侧槽口", "left", [-46, 0, 25]],
  ],
  11: [
    ["board_r_outer", "右侧两块", "XT30 朝前", "left", "xt"],
    ["board_l_outer", "左侧两块", "XT30 朝后", "right", "xt"],
  ],
  12: [
    ["buck", "小降压板", "左后侧 · 电感朝下", "left", [0, 7, -1.4]],
    ["usb_can", "USB2CAN", "托板右下方", "right"],
    ["head_tray", "头部托板", "从上方拧紧", "right", [-25, -36, 70]],
  ],
  13: [
    ["k1_muse_pi_pro", "K1 主板", "USB-A 朝左", "left"],
    ["head_tray", "托板", "对准四根支柱", "right"],
  ],
  14: [
    ["h3510_plug_l", "左轮电机", "沿小腿后缘", "left"],
    ["board_l_inner", "左侧转接板", "线口朝前", "left", [9, 6, 42.5]],
    ["board_r_inner", "右侧转接板", "线口朝后", "right", [-24, -11, 42.5]],
  ],
  16: [
    ["eye_L", "眼盖", "薄双面胶", "left"],
    ["front", "前壳", "鸡冠预埋 2 枚", "right"],
  ],
  17: [
    ["key_L", "翼内定位片", "插入约一半", "left"],
    ["rear", "后壳", "先穿电池线", "right"],
  ],
  18: [
    ["bolt_A1", "后底 A", "向前上方", "right"],
    ["bolt_B1", "前底 B", "向后上方", "left"],
  ],
  19: [["bolt_C1", "鸡冠 C", "朝嘴的方向", "left"]],
};

const ns = "http://www.w3.org/2000/svg";
function svg(tag, attrs, parent, text) {
  const n = document.createElementNS(ns, tag);
  for (const [k, v] of Object.entries(attrs)) n.setAttribute(k, v);
  if (text) n.textContent = text;
  parent.append(n);
  return n;
}
const limit = (x, lo, hi) => Math.max(lo, Math.min(hi, x));
export function diagram(overlay, pins, anchor, circuit, t, labels) {
  overlay.replaceChildren();
  if (!pins || (!circuit && !labels)) return;
  const w = overlay.clientWidth,
    h = overlay.clientHeight,
    small = w < 590;
  const fs = small ? 11 : 14,
    gap = small ? 8 : 22,
    boxH = small ? 38 : 50,
    margin = small ? 30 : 40;
  const points = pins.map(([id, name, detail, side, pos]) => {
    const point = anchor(id, pos);
    if (!point) return null;
    const [x, y] = point;
    const length = (s) => Array.from(s).reduce((n, ch) => n + (ch.charCodeAt(0) < 128 ? 0.6 : 1), 0);
    const width = Math.max(length(name) * fs, length(detail) * (fs - 2), small ? 49 : 69) + (small ? 18 : 26);
    const height = detail ? boxH : boxH - 14;
    return {
      color: cableColors[id],
      x,
      y,
      name,
      detail,
      width,
      height,
      left: side === "left",
      px: side === "left" ? gap : w - gap - width,
      py: limit(y - height / 2, margin, h - margin - height),
    };
  });
  const display = points.filter(Boolean);
  for (const side of [true, false]) {
    const group = display.filter((n) => n.left === side).sort((a, b) => a.py - b.py);
    let low = margin;
    for (const n of group) {
      n.py = Math.max(n.py, low);
      low = n.py + n.height + 7;
    }
    let high = h - margin;
    for (const n of group.reverse()) {
      n.py = Math.min(n.py, high - n.height);
      high = n.py - 7;
    }
  }
  const ink = circuit ? (circuit.power ? "#dc6509" : "#245fea") : "#1a1d22";
  if (circuit && !circuit.hip) {
    function line(a, b, progress, width = 4) {
      if (!a || !b) return;
      const bend = (a.x + b.x) / 2;
      const d = `M${a.x},${a.y} C${bend},${a.y} ${bend},${b.y} ${b.x},${b.y}`;
      for (const [stroke, weight, dash] of [
        ["#fff", width + 3, "none"],
        [ink, 2, ".022 .023"],
        [ink, width, limit(progress, 0, 1) + " 1"],
      ]) {
        svg(
          "path",
          {
            d,
            fill: "none",
            stroke,
            "stroke-width": weight,
            "stroke-dasharray": dash,
            "stroke-linecap": "round",
            pathLength: 1,
          },
          overlay,
        );
      }
    }
    if (circuit.split) {
      // One feed, then four equivalent outputs. The junction is schematic.
      const [battery, hub] = points;
      line(battery, hub, t / 0.35);
      for (const id of ["board_l_outer", "board_r_outer", "board_l_inner", "board_r_inner"]) {
        const socket = anchor(id, "xt");
        if (!socket || !hub) continue;
        const [x, y] = socket;
        line(hub, { x, y }, (t - 0.35) / 0.65, 2.8);
        svg("circle", { cx: x, cy: y, r: 4, fill: ink, stroke: "#fff", "stroke-width": 1.6 }, overlay);
      }
    } else {
      for (let i = 1; i < points.length; i++)
        line(points[i - 1], points[i], t * (points.length - 1) - (i - 1));
    }
  }
  for (const n of display) {
    const { x, y, width, height, px, py, name, detail, left } = n;
    const cy = py + height / 2;
    if (labels) {
      const sx = left ? px + width : px;
      svg(
        "path",
        {
          d: "M" + sx + "," + cy + " H" + (sx + (left ? 12 : -12)) + " L" + x + "," + y,
          fill: "none",
          stroke: n.color || "#666b74",
          "stroke-width": 1.1,
        },
        overlay,
      );
      svg("rect", { x: px, y: py, width, height, rx: 7, fill: "#fff", stroke: "#d9dce1" }, overlay);
      const tx = px + (small ? 8 : 12);
      svg(
        "text",
        {
          x: tx,
          y: cy + (detail ? -1 : fs * 0.33),
          fill: "#16181a",
          "font-size": fs,
          "font-weight": 650,
        },
        overlay,
        name,
      );
      if (detail) svg("text", { x: tx, y: cy + fs, fill: "#626771", "font-size": fs - 2 }, overlay, detail);
    }
    svg(
      "circle",
      {
        cx: x,
        cy: y,
        r: small ? 4 : 5,
        fill: n.color || (circuit ? ink : "#bae158"),
        stroke: "#fff",
        "stroke-width": 2,
      },
      overlay,
    );
    if (!circuit)
      svg(
        "circle",
        { cx: x, cy: y, r: small ? 5 : 6, fill: "none", stroke: "#242527", "stroke-width": 1 },
        overlay,
      );
  }
}
