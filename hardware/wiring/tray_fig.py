"""Plan view: K1 head tray, ports + plugs, collar opening, eye holders. -> out/tray.png"""
import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle
from matplotlib.collections import LineCollection
from figure_font import setup_font
import wlib

setup_font()

def zslice(tris, z0):
    segs = []
    for t in tris:
        pts = []
        for i in range(3):
            a, b = t[i], t[(i + 1) % 3]
            if (a[2] - z0) * (b[2] - z0) < 0:
                u = (z0 - a[2]) / (b[2] - a[2])
                pts.append((a + u * (b - a))[:2])
        if len(pts) == 2:
            segs.append(pts)
    return segs
new = wlib.load_stl("head_tray")
eyes = [wlib.load_stl(n) for n in ("eye_holder_l", "eye_holder_r")]
fig, ax = plt.subplots(figsize=(10, 10.5))
ax.add_patch(Circle((-15, 0), 57.5, fill=False, ls="--", lw=1.2, ec="0.45"))
ax.text(
    -15,
    -60.5,
    "虚线圈 = 下壳领口最窄处 (r 57.5, z 95)：托板要从这里竖着放进去",
    ha="center",
    va="top",
    fontsize=10,
    color="0.35",
)
for e in eyes:
    ax.add_collection(LineCollection(zslice(e, 75.0), colors="#d48ab6", lw=0.8))
ax.text(46, 0, "眼睛支架\n(选装)", ha="center", va="center", fontsize=9, color="#b0608f")
ax.add_collection(LineCollection(zslice(new, 69.5), colors="#1f5fbf", lw=1.6))
ax.add_collection(LineCollection(zslice(new, 85.0), colors="#1f5fbf", lw=2.4))
# K1
ax.add_patch(Rectangle((-35, -42.5), 56, 85, fc="#cfe8cf", ec="#2e7d32", lw=1.5, zorder=0))
for xc in (-26.0, -8.1):
    ax.add_patch(Rectangle((xc - 7.25, 25.5), 14.5, 20, fc="#b0b0b0", ec="k", lw=0.8))
    ax.add_patch(Rectangle((xc - 9.25, 45.5), 18.5, 13, fc="#ffcc80", ec="#e65100", lw=0.8, hatch="//", alpha=0.8))
ax.add_patch(Rectangle((10.8 - 8, 24), 16, 21.5, fc="#b0b0b0", ec="k", lw=0.8))
ax.text(10.8, 34.5, "网口", ha="center", va="center", fontsize=9)
ax.text(-17, 35.5, "USB ×4", ha="center", va="center", fontsize=9)
ax.text(-17, 52, "90° USB 插头", ha="center", va="center", fontsize=9, color="#bf360c")
ax.add_patch(Rectangle((21, -31.3 - 4.5), 8, 9, fc="#ffcc80", ec="#e65100", lw=0.8, hatch="//"))
ax.text(30, -31.3, "Type-C\n供电", ha="left", va="center", fontsize=9, color="#bf360c")
ax.text(-7, -5, "K1 (MUSE Pi Pro)", ha="center", va="center", fontsize=12, color="#2e7d32")
ax.text(-33.5, 0, "40 针排针", rotation=90, ha="center", va="center", fontsize=9, color="#2e7d32")
ax.annotate("40 针排针后面\n离板边 1.9 mm", (-41.5, 38), (-78, 62), fontsize=10, color="#1f5fbf",
            arrowprops=dict(arrowstyle="->", color="#1f5fbf"), ha="left")
ax.annotate("前沿、网口旁边\n离板边 1.0 mm", (26.6, 28), (30, 58), fontsize=10, color="#1f5fbf",
            arrowprops=dict(arrowstyle="->", color="#1f5fbf"), ha="left")
ax.annotate("右侧两根支柱\n离板边 1.5 mm", (-3, -48.6), (5, -72), fontsize=10, color="#1f5fbf",
            arrowprops=dict(arrowstyle="->", color="#1f5fbf"), ha="left")
ax.plot([], [], color="#1f5fbf", lw=2, label="K1 托板（底板 + 柱子截面）")
ax.legend(loc="lower left", fontsize=10, framealpha=0.9)
ax.set_aspect("equal")
ax.set_xlim(-82, 72)
ax.set_ylim(-80, 80)
ax.set_xlabel("x (mm)  →  机器人前方")
ax.set_ylabel("y (mm)  →  机器人左侧")
ax.set_title("K1 托板与插头位置（上下分壳）", fontsize=14)
ax.grid(alpha=0.25)
os.makedirs("out", exist_ok=True)
fig.tight_layout()
fig.savefig("out/tray.png", dpi=110)
print("ok")
