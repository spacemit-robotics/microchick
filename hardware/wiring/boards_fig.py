"""Where the four motor adapter boards can go: free volume on both sides of the mast -> out/boards_zone.png
Free-space test = dense surface samples of every neighbouring part inside the candidate box (none allowed)."""
import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import assembly_fig as A
import wlib
from adapters import BUCK, board
from assembly_fig import box

def samples(t, step=0.7):
    out = [t.reshape(-1, 3)]
    a, b, c = t[:, 0], t[:, 1], t[:, 2]
    area = 0.5 * np.linalg.norm(np.cross(b - a, c - a), axis=1)
    n = np.minimum(np.ceil(area / step ** 2).astype(int), 20000)
    rng = np.random.default_rng(0)
    for k in np.nonzero(n > 0)[0]:
        u = rng.random((n[k], 2))
        f = u.sum(1) > 1
        u[f] = 1 - u[f]
        out.append(a[k] + u[:, :1] * (b[k] - a[k]) + u[:, 1:] * (c[k] - a[k]))
    return np.concatenate(out)

NEIGH = [
    "chassis_l",
    "chassis_r",
    "j3507_l",
    "j3507_r",
    "head_tray",
    "usb_can",
    "link_l",
    "thigh_l",
    "pin_u_l",
    "washer_u_l",
    "link_r",
    "thigh_r",
    "pin_u_r",
    "washer_u_r",
    "k1_muse_pi_pro",
    "battery_6s850",
    "battery_strap",
]
PTS = {n: samples(wlib.load_stl(n)) for n in NEIGH}

def inside(b, shrink=0.15):
    x0, x1, y0, y1, z0, z1 = b
    hit = {}
    for n, p in PTS.items():
        m = ((p[:, 0] > x0 + shrink) & (p[:, 0] < x1 - shrink) & (p[:, 1] > y0 + shrink) & (p[:, 1] < y1 - shrink)
             & (p[:, 2] > z0 + shrink) & (p[:, 2] < z1 - shrink))
        if m.any():
            q = p[m]
            hit[n] = (int(m.sum()), np.round(q.min(0), 1).tolist(), np.round(q.max(0), 1).tolist())
    return hit

for name, b in (
    ("left  x-22..8  y3..34 z27..57", (-22, 8, 3, 34, 27, 57)),
    ("right x-22..8 y-34..-3 z27..57", (-22, 8, -34, -3, 27, 57)),
    ("left  wide x-22..34", (-22, 34, 3, 34, 27, 57)),
    ("left  high z27..67", (-22, 8, 3, 34, 27, 67)),
    ("right high z27..57.5 (under usb_can)", (-22, 8, -34, -3, 27, 57.5)),
    ("left deep y3..42", (-22, 8, 3, 42, 27, 57)),
):
    print(name, "->", inside(b) or "FREE")
# largest free box per side by growing each face of a seed
def grow(b, lim):
    b = list(b)
    for i, (sgn, stop) in enumerate(lim):
        while (b[i] * sgn < stop * sgn) and not inside([*b[:i], b[i] + sgn * 0.5, *b[i + 1:]]):
            b[i] += sgn * 0.5
    return b
for side, seed, lim in (
    ("left", (-15, 0, 8, 25, 35, 50), ((-1, -60), (1, 40), (-1, 3), (1, 45), (-1, 20), (1, 68))),
    ("right", (-15, 0, -25, -8, 35, 50), ((-1, -60), (1, 40), (-1, -45), (1, -3), (-1, 20), (1, 68))),
):
    g = grow(seed, lim)
    print(side, "largest free box from seed:", g, "size", [g[1] - g[0], g[3] - g[2], g[5] - g[4]])

# ---------------------------------------------------------------- figure
ZL, ZR = (-22, 8, 3, 26, 30, 57), (-22, 8, -26, -6, 30, 57)
print("zone left", inside(ZL) or "FREE", "| zone right", inside(ZR) or "FREE")
PUR = (0.66, 0.36, 0.86)
objs = A.base(A.link_done + [(A.T("thigh_l"), A.LEG), (A.T("head_tray"), A.LEG), (A.T("usb_can"), A.BLUE)])
objs += [(A.T(n), c) for n, c in (("link_r", A.LEG), ("thigh_r", A.LEG), ("pin_u_r", A.RED), ("washer_u_r", A.WASH))]
buck = (box(*BUCK), (0.17, 0.18, 0.22))
print("converter outline", inside(BUCK) or "FREE")
objs += [(box(*ZL), PUR), (box(*ZR), PUR), buck]
frame = [(x, y, z) for x in (-50, 36) for y in (-56, 56) for z in (-30, 104)]
fig, axs = plt.subplots(1, 2, figsize=(15, 8.6))
fig.subplots_adjust(left=0.01, right=0.99, top=0.88, bottom=0.10, wspace=0.04)
fig.suptitle("转接板放哪里：桅杆立板两侧（紫色 = 可用空间，每侧 2 块）", fontsize=19, y=0.975)
for ax, (title, view, labels) in zip(
    axs,
    (
        (
            "从左后方看",
            (22, 140),
            [
                ("左侧 2 块：左髋 + 左轮\n空间 长 30 × 深 23 × 高 27 mm", (-7, 26, 45), (0.22, 0.90)),
                ("桅杆立板（转接板贴在它侧面）", (-7, 1.5, 59), (0.74, 0.97)),
                ("托板底面左后方\n小降压板", (-35, 16, 65), (0.14, 0.65)),
                ("左大腿", (-45, 49, -2), (0.16, 0.12)),
            ],
        ),
        (
            "从右后方看",
            (22, -140),
            [
                ("右侧 2 块：右髋 + 右轮\n空间 长 30 × 深 20 × 高 27 mm", (-7, -26, 45), (0.78, 0.90)),
                ("USB2CAN（蓝色）\n在托板底面，正好在转接板上方", (-21, -32, 63), (0.83, 0.78)),
                ("右大腿", (-45, -49, -2), (0.86, 0.12)),
            ],
        ),
    ),
):
    img, ext, (R, U) = A.render(objs, *view, frame=frame, asp=0.96)
    ax.imshow(img, extent=ext, interpolation="lanczos")
    ax.set_xticks([])
    ax.set_yticks([])
    for sp in ax.spines.values():
        sp.set_color("#bbbbbb")
    for text, pt, (fx, fy) in labels:
        q = (float(np.dot(pt, R)), float(np.dot(pt, U)))
        ax.annotate(
            text,
            q,
            (fx, fy),
            textcoords="axes fraction",
            color=A.TXT,
            fontsize=13,
            ha="center",
            va="center",
            zorder=12,
            arrowprops=dict(arrowstyle="-|>", color=A.TXT, lw=1.3, shrinkA=2, shrinkB=1, mutation_scale=11),
            bbox=dict(fc="white", ec=A.TXT, lw=0.8, alpha=0.95, boxstyle="round,pad=0.3"),
        )
    ax.set_title(title, fontsize=16, pad=7, loc="left", fontweight="bold")
fig.text(
    0.5,
    0.035,
    "每侧叠放两块 28 × 19 mm 转接板。先试插两端接头，确认线束和上方模块之间有余量，再固定转接板。\n"
    "同侧两块板朝向一致。左侧 XT30 朝后，右侧 XT30 朝前。一分四电源线的四个分支可以互换。",
    ha="center",
    fontsize=14,
    linespacing=1.6,
)
fig.savefig("out/boards_zone.png", dpi=85)
print("ok out/boards_zone.png")

# ---------------------------------------------------------------- adapter board dimensions and connector clearances
YEL, BLK, GRN, GRN2 = (0.98, 0.80, 0.10), (0.15, 0.15, 0.17), (0.15, 0.62, 0.35), (0.10, 0.45, 0.60)
NAMES = {(1, 0): "左内", (1, 1): "左外", (-1, 0): "右内", (-1, 1): "右外"}
stacks = {1: [], -1: []}
for (side, layer), n in NAMES.items():
    pcb, xt, cab = board(side, layer)
    stacks[side] += [(box(*pcb), GRN if layer else GRN2), (box(*xt), YEL), (box(*cab), BLK)]
    e = [min(v[i] for v in (pcb, xt, cab)) if i % 2 == 0 else max(v[i] for v in (pcb, xt, cab)) for i in range(6)]
    print("board + plug + cable envelope", n, [round(v, 1) for v in e], inside(e) or "FREE")
# Omit the links and opposite stack in side views so both ends remain visible.
common = A.base() + [(A.T("battery_6s850"), A.BATT), (A.T("head_tray"), A.LEG),
                     (A.T("usb_can"), A.BLUE), buck]
def P3(side, layer, what):
    pcb, xt, cab = board(side, layer)
    b = dict(pcb=pcb, xt=xt, cab=cab)[what]
    y = b[3] if side > 0 else b[2]
    x = {"pcb": (b[0] + b[1]) / 2, "xt": b[1] - 6 if side < 0 else b[0] + 6, "cab": b[0] + 3 if side < 0 else b[1] - 3}[
        what
    ]
    return np.array([x, y, (b[4] + b[5]) / 2])
fig, axs = plt.subplots(1, 3, figsize=(22, 9.0))
fig.subplots_adjust(left=0.008, right=0.992, top=0.88, bottom=0.14, wspace=0.03)
fig.suptitle("电机供电   |   XT30 一分四，左右各接两块转接板", fontsize=19, y=0.975)
side_frame = [(x, 0, z) for x in (-66, 50) for z in (-14, 106)]
tray = [(A.T("head_tray"), A.LEG), (A.T("usb_can"), A.BLUE), buck]
tray_frame = [(x, y, z) for x in (-54, 34) for y in (-64, 64) for z in (55, 75)]
specs = (
    (common + stacks[1], "左侧视图   /   前方在左", (0, 90), side_frame,
     [("两块板叠放", P3(1, 1, "pcb"), (0.50, 0.93)),
      ("XT30 × 2\n朝后", P3(1, 1, "xt"), (0.87, 0.82)),
      ("电机线口 × 2\n朝前", P3(1, 1, "cab"), (0.14, 0.82)),
      ("电池", (-55, 22, 14), (0.86, 0.13))]),
    (tray, "托板底面   /   从电池一侧向上看", (-77, 180), tray_frame,
     [("小降压板\n电感朝下", (-30, 14, 63), (0.19, 0.92)),
      ("USB2CAN", (-15, -22, 58), (0.83, 0.90)),
      ("托板安装孔 × 4", (1, 7, 68), (0.48, 0.08))]),
    (common + stacks[-1], "右侧视图   /   前方在右", (0, -90), side_frame,
     [("两块板叠放", P3(-1, 1, "pcb"), (0.50, 0.93)),
      ("电机线口 × 2\n朝后", P3(-1, 1, "cab") + (0, 0, 4), (0.14, 0.82)),
      ("XT30 × 2\n朝前", P3(-1, 1, "xt"), (0.87, 0.82)),
      ("电池", (-55, -22, 14), (0.14, 0.13))]))
for ax, (parts, title, view, fr, labels) in zip(axs, specs):
    img, ext, (R, U) = A.render(parts, *view, frame=fr, asp=0.96)
    ax.imshow(img, extent=ext, interpolation="lanczos")
    ax.set_xticks([])
    ax.set_yticks([])
    for sp in ax.spines.values():
        sp.set_color("#bbbbbb")
    for text, pt, (fx, fy) in labels:
        q = (float(np.dot(pt, R)), float(np.dot(pt, U)))
        ax.annotate(
            text,
            q,
            (fx, fy),
            textcoords="axes fraction",
            color=A.TXT,
            fontsize=13,
            ha="center",
            va="center",
            zorder=12,
            arrowprops=dict(arrowstyle="-|>", color=A.TXT, lw=1.3, shrinkA=2, shrinkB=1, mutation_scale=11),
            bbox=dict(fc="white", ec=A.TXT, lw=0.8, alpha=0.95, boxstyle="round,pad=0.3"),
        )
    ax.set_title(title, fontsize=16, pad=7, loc="left", fontweight="bold")
fig.text(
    0.5,
    0.045,
    "板子按实测 28 × 19 mm、厚约 8 mm 画。黄色 = XT30 插头加电源线弯折需要的空间（28 mm），"
    "黑色 = 电机线插头加弯折（12 mm）。\n"
    "每台电机接一块转接板，内外层按走线安排。侧视图省略连杆和对侧板组。小降压板只示意位置，给 K1 供电。"
    "电机电源线不经过降压板。",
    ha="center",
    fontsize=14,
    linespacing=1.6,
)
fig.savefig("out/boards_layout.png", dpi=80)
print("ok out/boards_layout.png")
