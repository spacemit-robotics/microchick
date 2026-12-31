"""Two side elevations of the same harness centerlines as the interactive guide."""

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

import assembly_fig as A
from adapters import board
from body_route import hip_route
from leg_route import OUT, S0, side_route

INK, SUB = "#17191D", "#545E69"


def panel(ax, side, sign, name, color):
    # Orthographic side view: the left elevation faces left, the right faces right.
    suffix = side[0]
    parts = [(A.T(k), c) for k, c in (
        ("chassis_" + suffix, A.GREY), ("j3507_" + suffix, A.DARK),
        ("battery_6s850", A.LEG), ("head_tray", A.DARK), ("imu_dm_l1", A.DARK),
    )]
    frame = [(x, 0, z) for x in (-75, 75) for z in (-63, 76)]
    img, ext, _ = A.render(parts, 0, sign * 90, frame=frame, ppm=5, asp=1.08)
    ax.imshow(img, extent=ext, alpha=0.55, interpolation="lanczos")
    ax.set(xlim=(-78, 78), ylim=(-62, 79), aspect="equal")
    ax.set_xticks([])
    ax.set_yticks([])
    for spine in ax.spines.values():
        spine.set_color("#DDE1E6")
    ax.set_title(name, loc="left", color=color, fontsize=16, weight="bold", pad=12)
    ax.set_title("前方在左" if sign > 0 else "前方在右", loc="right", color=SUB, fontsize=12, pad=13)
    for (x, X, _, _, z, Z), fill in zip(board(sign, 1), ("#576273", "#FFBE3F", "#21252C")):
        ax.add_patch(Rectangle((min(-sign*x, -sign*X), z), X-x, Z-z, fc=fill, ec="white", lw=0.8))

    wheel = dict(side_route(S0, side))["to adapter"]
    ax.plot(-sign * wheel[:, 0], wheel[:, 2], "--", color="#667381", lw=1.7)
    line = hip_route(side)
    x, z = -sign * line[:, 0], line[:, 2]
    for stroke, width in (("white", 8), (color, 4.6)):
        ax.plot(x, z, color=stroke, lw=width, solid_capstyle="round")
    ax.scatter(x[[0, -1]], z[[0, -1]], s=105, color=color, edgecolors="white", lw=1.8, zorder=5)

    def label(text, xy, at, ink=INK):
        ax.annotate(text, xy, at, fontsize=11, color=ink, ha="center", va="center",
                    arrowprops=dict(arrowstyle="-", lw=1.1, color=ink, shrinkB=5),
                    bbox=dict(boxstyle="round,pad=0.32", fc="white", ec="#DEE3E8"))
    label("J3507  下方出线", (x[0], z[0]), (20, -49), color)
    label("前端线口" if sign > 0 else "后端线口", (x[-1], z[-1]), (-47, 58), color)
    label("XT30", (23 if sign > 0 else 19, 45 if sign > 0 else 39), (45, 58))
    mid = abs(z-3).argmin()
    label(
        "从机身前侧上行" if sign > 0 else "沿电池右侧上行",
        (x[mid], z[mid]),
        (-55, -14) if sign > 0 else (-7, -14),
        color,
    )
    ax.text(0, 2, "左髋" if sign > 0 else "右髋", ha="center", va="center", fontsize=13, color="white",
            bbox=dict(boxstyle="round,pad=0.24", fc="#545B66", ec="none"))


if __name__ == "__main__":
    fig, axs = plt.subplots(1, 2, figsize=(13, 7.7))
    fig.subplots_adjust(left=0.035, right=0.965, bottom=0.125, top=0.85, wspace=0.06)
    fig.text(0.035, 0.94, "髋电机走线", fontsize=23, weight="bold", color=INK)
    fig.text(0.965, 0.94, "J3507   /   SH1.0   8P + 3P", ha="right", fontsize=13, color=SUB)
    panel(axs[0], "left", 1, "左髋  ·  接前端", "#185ACB")
    panel(axs[1], "right", -1, "右髋  ·  接后端", "#8D39C9")
    fig.text(
        0.035,
        0.07,
        "彩色实线表示髋电机线束，灰色虚线表示轮电机线的机身段。"
        "每台电机的 8P 和 3P 插头接同一块板，图中以髋电机接外层板为例。",
        fontsize=12,
        color=INK,
    )
    fig.text(
        0.035,
        0.026,
        "侧视图省略连杆及外壳。断开电池 XT30，手动活动双腿，检查底盘接缝、绑带和连杆附近的线束。",
        fontsize=11,
        color=SUB,
    )
    OUT.mkdir(exist_ok=True)
    fig.savefig(OUT / "hip_route.png", dpi=155)
