"""Picture for `microchick-check zero`: what to measure (hip motor centre -> wheel axle centre) at two leg lengths."""
import numpy as np
import assembly_fig as A
import wlib
plt, P = A.plt, wlib.P
LEG = [n for n in wlib.LINK if wlib.LINK[n] != "base_link" and n.endswith("_l")]
def leg(z, col, tyre):
    pose = P.leg_pose(z)
    out = []
    for n in LEG:
        t = wlib.load_stl(n)
        m = wlib.xform(wlib.LINK[n], pose)
        out.append((t @ m[:3, :3].T + m[:3, 3], tyre if n.startswith("tyre") else col))
    return out, pose
body = [(wlib.load_stl(n), A.GREY) for n in ("chassis_l", "chassis_r", "head_tray")] + [
    (wlib.load_stl("j3507_l"), A.DARK)
]
frame = np.array([[x, y, z] for x in (-175, 75) for y in (0, 95) for z in (-185, 104)], float)
fig, axs = plt.subplots(1, 2, figsize=(16, 9.8))
for ax, z, title, hint in (
    (axs[0], -100.0, "第 1 次：腿收到 100 mm 左右", "例：读数 101.5"),
    (axs[1], -135.0, "第 2 次：换一个长度（至少差 15 mm），如 130–140 mm", "例：读数 136.0"),
):
    leg_parts, p = leg(z, A.NEW, A.TYRE)
    img, ext, (R, U) = A.render(body + leg_parts, 4, 90, frame=frame, ppm=6.0)
    ax.imshow(img, extent=ext)
    ax.axis("off")

    def pr(q):
        return np.array([np.array(q, float) @ R, np.array(q, float) @ U])
    s, w = pr((0, 95, 0)), pr((p["W"][0], 95, p["W"][1]))
    ax.plot([s[0], w[0]], [s[1], w[1]], color=A.RED, lw=3.2, solid_capstyle="butt", zorder=5)
    for q in (s, w):
        ax.plot(q[0], q[1], "o", ms=13, mfc="none", mec=A.RED, mew=2.6, zorder=6)
        ax.plot(q[0], q[1], "+", ms=15, color=A.RED, mew=2.0, zorder=6)
    mid = 0.5 * (s + w)
    ax.text(
        mid[0] - 10,
        mid[1],
        "量这段\n中心到中心",
        color=A.RED,
        fontsize=17,
        ha="right",
        va="center",
        bbox=dict(fc="white", ec=A.RED, lw=1.2, boxstyle="round,pad=0.3"),
        zorder=7,
    )
    ax.annotate(
        "髋电机中心\n大腿根部正中的圆孔（Ø9）",
        xy=s,
        xytext=(s[0] + 62, s[1] + 26),
        fontsize=14,
        va="center",
        arrowprops=dict(arrowstyle="-", color="0.25", lw=1.2),
        zorder=7,
    )
    ax.annotate(
        "轮轴中心\n轮毂正中的圆孔（Ø7.6）",
        xy=w,
        xytext=(w[0] + 62, w[1] - 6),
        fontsize=14,
        va="center",
        arrowprops=dict(arrowstyle="-", color="0.25", lw=1.2),
        zorder=7,
    )
    ax.text(w[0] + 62, w[1] - 36, hint, fontsize=14, color="0.35")
    h = pr((62, 0, 60))
    h0 = pr((30, 0, 60))
    ax.annotate("机头", xy=h, xytext=h0, fontsize=14, va="center", arrowprops=dict(arrowstyle="-|>", color="0.3", lw=2))
    ax.set_title(title, fontsize=18, loc="left")
fig.suptitle(
    "髋零位（microchick-check zero）：每条腿量两次“髋电机中心 → 轮轴中心”的距离，电机不上电", fontsize=20, y=0.985
)
fig.text(
    0.02,
    0.035,
    "量的时候腿扶住别动（或把轮子垫在东西上），量完再换长度。"
    "卡尺 / 钢尺对准两个孔的中心即可，差 1 mm 没关系，程序会用两次的结果互相核对。",
    fontsize=14.5,
    color="0.2",
)
fig.text(
    0.02,
    0.008,
    "想量得更准：卡尺量两个孔的上边缘到上边缘，读数减 0.8 mm 就是中心距。"
    "  顺序：左腿第 1 次 → 左腿第 2 次 → 右腿第 1 次 → 右腿第 2 次。",
    fontsize=14.5,
    color="0.2",
)
fig.tight_layout(rect=(0, 0.06, 1, 0.95))
fig.savefig("out/zero.png", dpi=110)
