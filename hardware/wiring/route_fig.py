"""Overlay the wheel harness on sections of the installed left leg and covers."""

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from matplotlib.lines import Line2D

import leg_route as cable
from figure_font import setup_font
from wlib import P, apply, assembly_meshes, slice_y, xform

setup_font()
# Drawing planes in the hip frame (mm). The shell is sectioned at the calf.
planes = {"cover_front": 53, "cover_rear": 53, "battery_6s850": 0, "chassis_l": 30,
          "thigh_l": 46, "link_l": 46, "calf_l": 53, "h3510_stator_l": 63, "tyre_l": 80}
parts = [(n, link, tr) for n, link, tr in assembly_meshes() if n in planes]
palette = {
    "calf": ("#B12B68", "轮电机沿小腿后缘"),
    "knee span": ("#038B89", "膝轴绕线"),
    "thigh": ("#27334B", "大腿内侧"),
    "hip loop": ("#D7640A", "髋部活动余量"),
    "to adapter": ("#3165BC", "电池侧面至转接板"),
}
fig, axs = plt.subplots(1, 3, figsize=(16, 10))
for ax, title, z in zip(axs, ("蹲下", "站立", "伸腿"), (P.Z_CROUCH, P.Z_STAND, P.Z_EXT)):
    pose = P.leg_pose(z)
    for name, link, triangles in parts:
        world = apply(xform(link, pose), triangles.reshape(-1, 3)).reshape(-1, 3, 3)
        seg = slice_y(world, planes[name])
        if len(seg):
            color = "#DCAB42" if name.startswith("cover_") else "#8794A6"
            ax.add_collection(LineCollection(seg, colors=color, linewidths=1.1))
    for section, nodes in cable.route(pose):
        x, _, height = zip(*nodes)
        ax.plot(x, height, color=palette[section][0], lw=3.5, solid_capstyle="round")
    for label, point, offset in (("轮电机", cable.calf_nodes[0], (26, -22)),
                                 ("左侧前端线口", cable.body_nodes[-1], (-37, 30))):
        link = "calf_l" if label == "轮电机" else "base_link"
        x, _, h = apply(xform(link, pose), point)
        ax.scatter(x, h, color="#27334B", edgecolors="white", zorder=5)
        ax.annotate(label, (x, h), xytext=offset, textcoords="offset points",
                    arrowprops=dict(arrowstyle="-", color="#33425D"), fontsize=11,
                    bbox=dict(facecolor="white", alpha=0.93, edgecolor="none", pad=1.5))
    ax.set_title(f"{title}    轮轴高度 {z:.0f} mm", fontsize=14, pad=12)
    ax.set_aspect("equal")
    ax.set_xlim(-125, 90)
    ax.set_ylim(-202, 148)
    ax.grid(alpha=0.18)
    ax.tick_params(colors="#536176")
    for spine in ax.spines.values():
        spine.set_color("#CED4DA")
fig.suptitle("轮电机走线  |  左腿外侧视图", fontsize=21, y=0.97)
fig.legend(handles=[Line2D([], [], color=color, lw=4, label=label) for color, label in palette.values()],
           loc="upper center", bbox_to_anchor=(0.5, 0.932), ncol=5, frameon=False, fontsize=13)
fig.text(0.5, 0.043,
         "沿小腿后缘固定，膝部绕轴后转入大腿内侧。髋部留出活动余量，沿电池侧面向上。图中以内层板为例。\n"
         "左轮线从板组上方绕到前端，右轮线接在后端。合壳前断电检查全行程，确认不拉扯、不擦轮、不夹线。",
         ha="center", va="center", linespacing=1.55, fontsize=12)
fig.tight_layout(rect=(0.01, 0.08, 0.99, 0.88))
fig.savefig(cable.OUT / "leg_route.png", dpi=110)
