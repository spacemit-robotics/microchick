"""Side views (x-z) of four y layers: fixed parts black, leg parts swept over crouch..extended in colour."""
import os
import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from figure_font import setup_font
from wlib import P, ROOT, apply, assembly_meshes, outline, poses, slice_y, xform

OUT = os.path.join(ROOT, "hardware", "wiring", "out")
os.makedirs(OUT, exist_ok=True)

setup_font()
meshes = {name: (link, triangles) for name, link, triangles in assembly_meshes()}

PS = poses(6.0)
LAYERS = [("内侧走线空间    y = 39.5 mm", 39.5), ("大腿与连杆    y = 46 mm", 46.0),
          ("小腿    y = 53 mm", 53.0), ("小腿外侧    y = 58.5 mm", 58.5)]
COL = {"thigh_l": "tab:orange", "link_l": "tab:green", "calf_l": "tab:red", "wheel_l": "tab:purple"}
fig, axs = plt.subplots(2, 2, figsize=(16, 15))
for ax, (title, y0) in zip(axs.flat, LAYERS):
    for n, (lk, tr) in meshes.items():
        if lk == "base_link":
            s = slice_y(tr, y0)
            if len(s):
                ax.add_collection(LineCollection(s, colors=outline(n), linewidths=1.0))
        elif lk.endswith("_l"):
            for p in PS:
                s = slice_y(apply(xform(lk, p), tr.reshape(-1, 3)).reshape(-1, 3, 3), y0)
                if len(s):
                    ax.add_collection(LineCollection(s, colors=COL.get(lk, "b"), linewidths=0.5, alpha=0.35))
    for key, c in (("K", "tab:orange"), ("C", "tab:green"), ("W", "tab:red")):
        tr = np.array([p[key] for p in poses(2.0)])
        ax.plot(tr[:, 0], tr[:, 1], "--", color=c, lw=1)
    ax.plot(*P.LEG_U, "g^")
    ax.plot(0, 0, "k+", ms=12)
    ax.set_title(title)
    ax.set_aspect("equal")
    ax.set_xlim(-142, 96)
    ax.set_ylim(-171, 170)
    ax.grid(alpha=0.3)
fig.suptitle("左腿活动范围    |    每 6 mm 取一个姿态，虚线表示关节与轮轴的运动轨迹\n橙色轮廓为前壳，蓝色轮廓为后壳")
fig.tight_layout()
fig.savefig(os.path.join(OUT, "layers.png"), dpi=96)
print("ok", os.path.join(OUT, "layers.png"))
