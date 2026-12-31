"""Where the 14 heat-set inserts go on the printed skeleton parts (left side shown, right mirrored). -> out/inserts.png
Meshes from resources/meshes (robot frame, stand pose); hole positions from hardware/cad/cad_build.py /
microchick.geometry.
Own orthographic projection + painter's algorithm (matplotlib 3D hides / reorders markers)."""
import os
import math
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from figure_font import setup_font
from matplotlib.collections import PolyCollection
from matplotlib.patches import Circle
import wlib
from microchick import geometry as P

setup_font()
S = P.STAND
RED, GREY = "#e02020", "#555555"

def keel_pt(x, y=7.0):
    cx, cy, cz = P.EGG_C
    ax, ay, az = P.EGG_R
    p = np.array([x, y, cz - az * math.sqrt(1 - ((x - cx) / ax) ** 2 - ((y - cy) / ay) ** 2)])
    a = -np.array([(p[0] - cx) / ax**2, (p[1] - cy) / ay**2, (p[2] - cz) / az**2])
    a /= np.linalg.norm(a)
    lo, hi = 0.0, 6.0
    for _ in range(50):
        t = 0.5 * (lo + hi)
        q = p + a * t
        k = sum(((v - c) / (r - P.SHELL_T)) ** 2 for v, c, r in zip(q, P.EGG_C, P.EGG_R))
        lo, hi = (t, hi) if k > 1.0 else (lo, t)
    return p + a * (0.5 * (lo + hi))             # hole mouth on the boss end face

def panel(ax, name, elev, azim, marks, title, color, pad=(30, 30, 18, 18)):
    t = wlib.load_stl(name)
    e, a = math.radians(elev), math.radians(azim)
    v = np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])
    right = np.cross([0, 0, 1.0], v)
    right /= np.linalg.norm(right)
    up = np.cross(v, right)
    n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
    keep = n @ v > 1e-6
    t, n = t[keep], n[keep]
    order = np.argsort(t.mean(1) @ v)
    t, n = t[order], n[order]
    light = v + 0.45 * up + 0.35 * right
    light /= np.linalg.norm(light)
    sh = 0.42 + 0.58 * np.clip(n @ light, 0, 1)
    xy = np.stack([t @ right, t @ up], -1)
    cols = np.outer(sh, color)
    ax.add_collection(PolyCollection(xy, facecolors=cols, edgecolors=cols, linewidths=0.3))
    lo, hi = xy.reshape(-1, 2).min(0), xy.reshape(-1, 2).max(0)
    ax.set_xlim(lo[0] - pad[0], hi[0] + pad[1])
    ax.set_ylim(lo[1] - pad[2], hi[1] + pad[3])
    ax.set_aspect("equal")
    ax.axis("off")
    for kind, p, label, (dx, dy), ha in marks:
        q = np.array([np.dot(p, right), np.dot(p, up)])
        if kind == "in":
            ax.add_patch(Circle(q, 4.6, fill=False, ec=RED, lw=3.2, zorder=10))
            ax.add_patch(Circle(q, 1.1, fc=RED, ec="none", zorder=11))
        else:
            ax.plot(
                [q[0] - 3.2, q[0] + 3.2],
                [q[1] - 3.2, q[1] + 3.2],
                color=GREY,
                lw=3.0,
                zorder=10,
                solid_capstyle="round",
            )
            ax.plot(
                [q[0] - 3.2, q[0] + 3.2],
                [q[1] + 3.2, q[1] - 3.2],
                color=GREY,
                lw=3.0,
                zorder=10,
                solid_capstyle="round",
            )
        if label:
            col = RED if kind == "in" else GREY
            ax.annotate(label, q, (q[0] + dx, q[1] + dy), color=col, fontsize=13, ha=ha, va="center", zorder=12,
                        arrowprops=dict(arrowstyle="-", color=col, lw=1.4, shrinkA=2, shrinkB=9),
                        bbox=dict(fc="white", ec=col, lw=0.8, alpha=0.95, boxstyle="round,pad=0.3"))
    ax.set_title(title, fontsize=15, pad=6)

ux, uz = P.LEG_U
k1, k2 = keel_pt(-28.0), keel_pt(18.0)
yo, yc = P.Y_THIGH[1], P.Y_CALF[1]
GRY, ORG = (0.80, 0.82, 0.86), (1.0, 0.70, 0.36)
fig = plt.figure(figsize=(19, 15.5))
gs = fig.add_gridspec(
    2, 3, height_ratios=[1.25, 1.0], left=0.01, right=0.99, top=0.925, bottom=0.07, wspace=0.03, hspace=0.10
)
fig.suptitle(
    "热熔铜螺母压在哪里        红圈 = 压螺母        灰叉 = 不要压        （图为左侧零件，右侧镜像对称）",
    fontsize=19,
    y=0.985,
)
panel(fig.add_subplot(gs[0, 0]), "chassis_l", 32, 118,
      [("in", (-15, 7, 68), "① 桅杆顶  2 个\n从顶面往下压", (38, 22), "left"), ("in", (1, 7, 68), "", (0, 0), "left"),
       ("in", (ux, P.Y_UBOSS[1], uz), "② U 轴凸台  1 个\n从朝外的端面压\n是通孔：压平就停", (-30, 34), "right")],
      "底盘（左半） 从外侧后上方看", GRY, pad=(55, 50, 12, 30))
panel(
    fig.add_subplot(gs[0, 1]),
    "chassis_l",
    -38,
    62,
    [
        ("in", k1, "③ 龙骨凸台  2 个\n从凸台底端面压\n孔是斜的，烙铁顺着凸台方向", (20, -26), "center"),
        ("in", k2, "", (0, 0), "left"),
    ],
    "底盘（左半） 从下面看",
    GRY,
    pad=(30, 30, 45, 10),
)
panel(fig.add_subplot(gs[0, 2]), "chassis_l", 0, 90,
      [("in", (-15, 7, 68), "① 桅杆顶 ×2", (-34, 12), "right"), ("in", (1, 7, 68), "", (0, 0), "left"),
       ("in", (ux, P.Y_UBOSS[1], uz), "② U 轴凸台 ×1", (40, 14), "left"),
       ("in", k1, "③ 龙骨 ×2", (30, -16), "left"), ("in", k2, "", (0, 0), "left")],
      "底盘（左半） 正侧面：五个位置总览", GRY, pad=(55, 55, 28, 24))
hub = [
    ("no", (12.0 * math.cos(i * math.pi / 3), yo, 12.0 * math.sin(i * math.pi / 3)), "", (0, 0), "left")
    for i in range(6)
]
hub[1] = ("no", hub[1][1], "这 6 个是螺丝过孔\n不压", (-18, 34), "center")
panel(
    fig.add_subplot(gs[1, 0]),
    "thigh_l",
    0,
    90,
    [
        (
            "in",
            (S["K"][0], yo, S["K"][1]),
            "④ 大腿膝盖端  1 个\n从有 6 个沉孔的这一面压\n（孔这面大、背面小）",
            (-6, 34),
            "center",
        )
    ]
    + hub,
    "大腿  外侧面",
    ORG,
    pad=(22, 16, 14, 52),
)
panel(fig.add_subplot(gs[1, 1]), "link_l", 0, 90,
      [("in", (S["C"][0], yo, S["C"][1]), "⑤ 连杆这一头  1 个\n孔一面大、一面小\n从大的那面压", (6, 30), "center"),
       ("no", (S["U"][0], yo, S["U"][1]), "另一头：两面一样大的通孔\n是转轴孔，不压", (4, -28), "center")],
      "连杆  外侧面", ORG, pad=(34, 34, 44, 46))
panel(fig.add_subplot(gs[1, 2]), "calf_l", 0, 90,
      [("no", (S["K"][0], yc, S["K"][1]), "小腿上这两个 4.1 mm 孔\n都是转轴孔，不压", (-52, -40), "right"),
       ("no", (S["C"][0], yc, S["C"][1]), "", (0, 0), "left")],
      "小腿  一个都不压", ORG, pad=(70, 16, 10, 16))
fig.text(
    0.5,
    0.022,
    "骨架 14 枚　底盘每半边 5 枚（① 2 + ② 1 + ③ 2），大腿 ④ 和连杆 ⑤ 左右各 1 枚。\n"
    "前壳鸡冠另装 2 枚，整机共 16 枚 M3×4。压至端面齐平。两块翼内定位片直接插入，不装螺母。",
    ha="center",
    fontsize=15,
    linespacing=1.6,
)
os.makedirs("out", exist_ok=True)
fig.savefig("out/inserts.png", dpi=90)
print("ok")
