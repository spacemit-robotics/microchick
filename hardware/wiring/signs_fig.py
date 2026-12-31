"""Picture for `microchick-check signs`: how far to fold a leg (hip ~30 deg) and which way is "wheel forward"."""
import math
import numpy as np
import assembly_fig as A
import wlib
plt, P = A.plt, wlib.P
LEG = [n for n in wlib.LINK if wlib.LINK[n] != "base_link" and n.endswith("_l")]
def leg(z, col, tyre=None, dy=0.0):
    pose = P.leg_pose(z)
    out = []
    for n in LEG:
        t = wlib.load_stl(n)
        m = wlib.xform(wlib.LINK[n], pose)
        out.append(
            (t @ m[:3, :3].T + m[:3, 3] + np.array([0.0, dy, 0.0]), (tyre or col) if n.startswith("tyre") else col)
        )
    return out, pose
body = [(wlib.load_stl(n), A.GREY) for n in ("chassis_l", "chassis_r", "head_tray")] + [
    (wlib.load_stl("j3507_l"), A.DARK)
]
Z0, Z1 = -150.0, -106.0
a0 = math.degrees(P.joint_angles(P.leg_pose(Z0))["hip"])
a1 = math.degrees(P.joint_angles(P.leg_pose(Z1))["hip"])
l0, p0 = leg(Z0, (0.80, 0.82, 0.86), (0.66, 0.66, 0.68), dy=-60.0)
l1, p1 = leg(Z1, A.NEW, A.TYRE)
frame = np.array([[x, y, z] for x in (-170, 70) for y in (0, 95) for z in (-188, 104)], float)
fig, axs = plt.subplots(1, 2, figsize=(16, 9.6))
# ---- panel 1: fold the leg
img, ext, (R, U) = A.render(body + l0 + l1, 4, 90, frame=frame, ppm=6.0)
ax = axs[0]
ax.imshow(img, extent=ext)
ax.axis("off")


def pr(p):
    return (np.array(p, float) @ R, np.array(p, float) @ U)
w0, w1 = pr((p0["W"][0], 60, p0["W"][1])), pr((p1["W"][0], 60, p1["W"][1]))
ax.annotate(
    "",
    xy=(w1[0] + 46, w1[1]),
    xytext=(w0[0] + 46, w0[1]),
    arrowprops=dict(arrowstyle="-|>", color=A.RED, lw=3.5, mutation_scale=28),
)
for w in (w0, w1):
    ax.plot([w[0], w[0] + 52], [w[1], w[1]], color=A.RED, lw=1.2, ls="--")
ax.text(
    w0[0] + 52,
    0.5 * (w0[1] + w1[1]),
    "轮子往身体方向\n推上去 4–5 cm\n（= 髋转约 30°）",
    color=A.RED,
    fontsize=17,
    va="center",
    ha="left",
    bbox=dict(fc="white", ec=A.RED, lw=1.2, boxstyle="round,pad=0.35"),
)
ax.text(0.60, 0.50, "灰色：腿自然垂着（开始）", color="0.4", fontsize=15, ha="left", transform=ax.transAxes)
ax.text(0.60, 0.44, "橙色：推上去后停住（结束）", color=A.NEW, fontsize=15, ha="left", transform=ax.transAxes)
s = pr((0, 60, 0))
ax.plot(*s, "o", color="k", ms=6)
ax.annotate(
    "髋电机轴（腿绕它转）",
    xy=s,
    xytext=(s[0] + 70, s[1] + 12),
    fontsize=13,
    va="center",
    arrowprops=dict(arrowstyle="-", color="0.3", lw=1),
)
ax.annotate(
    "机头",
    xy=(pr((62, 0, 60))[0], pr((62, 0, 60))[1]),
    xytext=(pr((30, 0, 60))[0], pr((30, 0, 60))[1]),
    fontsize=14,
    va="center",
    arrowprops=dict(arrowstyle="-|>", color="0.3", lw=2),
)
ax.set_title("① ②  收腿：左腿、右腿各做一次", fontsize=18, loc="left")
ax.text(
    0.0,
    -0.04,
    "不用很准：轮子上移 2.5 cm 以上就算数，推到 4–5 cm 最稳妥；推上去后扶住别动",
    transform=ax.transAxes,
    fontsize=13.5,
    color="0.25",
)
# ---- panel 2: wheel forward
ls, ps = leg(-100.0, A.LEG, A.TYRE)
img, ext, (R, U) = A.render(body + ls, 4, 90, frame=frame, ppm=6.0)
ax = axs[1]
ax.imshow(img, extent=ext)
ax.axis("off")


def pr(p):
    return (np.array(p, float) @ R, np.array(p, float) @ U)
c = pr((ps["W"][0], 60, ps["W"][1]))
r = 44.0
th = np.radians(np.linspace(200, 20, 60))            # over the top, towards the front (picture left = front)
ax.plot(c[0] + r * np.cos(th), c[1] + r * np.sin(th), color=A.RED, lw=3.5)
ax.annotate(
    "",
    xy=(c[0] + r * math.cos(th[0] + 0.02) - 3, c[1] + r * math.sin(th[0]) - 12),
    xytext=(c[0] + r * math.cos(th[0]), c[1] + r * math.sin(th[0])),
    arrowprops=dict(arrowstyle="-|>", color=A.RED, lw=3.5, mutation_scale=28),
)
ax.text(
    c[0] + 56,
    c[1] + 30,
    "轮子顶部朝机头方向转\n转半圈左右，然后停住",
    color=A.RED,
    fontsize=17,
    va="center",
    ha="left",
    bbox=dict(fc="white", ec=A.RED, lw=1.2, boxstyle="round,pad=0.35"),
)
ax.annotate(
    "机头",
    xy=(pr((62, 0, 60))[0], pr((62, 0, 60))[1]),
    xytext=(pr((30, 0, 60))[0], pr((30, 0, 60))[1]),
    fontsize=14,
    va="center",
    arrowprops=dict(arrowstyle="-|>", color="0.3", lw=2),
)
ax.set_title("③ ④  转轮：左轮、右轮各做一次", fontsize=18, loc="left")
ax.text(
    0.0,
    -0.04,
    "图是从左侧看（机头在画面左边）；两个轮子都按“轮顶朝机头”转，就是小车往前开的方向",
    transform=ax.transAxes,
    fontsize=13.5,
    color="0.25",
)
fig.suptitle("方向标定（microchick-check signs）：电机全程不上电，机器人抬着，一次只动一个关节", fontsize=20, y=0.985)
fig.tight_layout(rect=(0, 0.03, 1, 0.95))
fig.savefig("out/signs.png", dpi=110)
print("hip %.1f -> %.1f deg (%.1f), axle %.0f -> %.0f mm" % (a0, a1, a1 - a0, Z0, Z1))
