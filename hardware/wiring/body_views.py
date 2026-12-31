"""Body interior: x-z slices at several y and x-y slices at several z (fixed parts only + legs at 3 poses)."""
import os
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from figure_font import setup_font
from wlib import P, ROOT, apply, assembly_meshes, outline, slice_y, xform

OUT = os.path.join(ROOT, "hardware", "wiring", "out")

setup_font()
meshes = {name: (link, triangles) for name, link, triangles in assembly_meshes()}

def slice_axis(tr, ax_i, v):
    perm = {1: [0, 1, 2], 2: [0, 2, 1]}[ax_i]          # put the cut axis in slot 1, keep (x, other)
    return slice_y(tr[:, :, perm], v)
fig, axs = plt.subplots(2, 4, figsize=(22, 13))
PS3 = [P.leg_pose(z) for z in (P.Z_CROUCH, P.Z_STAND, P.Z_EXT)]
for ax, y0 in zip(axs[0], (2.0, 12.0, 24.0, 30.0)):
    for n, (lk, tr) in meshes.items():
        if lk == "base_link":
            s = slice_axis(tr, 1, y0)
            if len(s):
                ax.add_collection(LineCollection(s, colors=outline(n), linewidths=1.0))
    ax.set_title("侧剖面   y = %.0f mm" % y0)
    ax.set_aspect("equal")
    ax.set_xlim(-142, 96)
    ax.set_ylim(-89, 170)
    ax.grid(alpha=0.3)
for ax, z0 in zip(axs[1], (-35.0, -10.0, 15.0, 45.0)):
    for n, (lk, tr) in meshes.items():
        if lk.endswith("_r"):
            continue  # mirror the left leg at each height
        ps = [None] if lk == "base_link" else PS3
        for p in ps:
            t = tr if p is None else apply(xform(lk, p), tr.reshape(-1, 3)).reshape(-1, 3, 3)
            for side in (1, -1):
                tt = t.copy()
                if p is not None and side < 0:
                    tt[:, :, 1] *= -1
                if p is None and side < 0:
                    continue
                s = slice_axis(tt, 2, z0)
                if len(s):
                    ax.add_collection(
                        LineCollection(
                            s, colors=outline(n) if p is None else "tab:orange", linewidths=0.8 if p is None else 0.5
                        )
                    )
    ax.set_title("水平剖面   z = %.0f mm" % z0)
    ax.set_aspect("equal")
    ax.set_xlim(-142, 96)
    ax.set_ylim(-105, 105)
    ax.grid(alpha=0.3)
fig.suptitle("机身剖面    |    橙色为前壳，蓝色为后壳，灰色为骨架与电控，浅橙线为蹲下、站立和伸腿三种姿态", fontsize=17)
fig.tight_layout()
fig.savefig(os.path.join(OUT, "body.png"), dpi=96)
print("ok")
