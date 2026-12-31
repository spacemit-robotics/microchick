"""How the battery is held: stands on the battery floor between the front wall and the rear stop, one 15 mm
hook-and-loop strap through the two floor slots -> out/battery.png"""
import numpy as np
import assembly_fig as A
import wlib
plt = A.plt
both = [(wlib.load_stl(n), A.GREY) for n in ("chassis_l", "chassis_r")]
batt, strap = wlib.load_stl("battery_6s850"), wlib.load_stl("battery_strap")
UP = np.array([0, 0, 70.0])
def box(x, y, z):
    return np.array([[a, b, c] for a in x for b in y for c in z], float)
fig, axs = plt.subplots(1, 3, figsize=(21, 10.2))
note = dict(fontsize=14.5, va="center", arrowprops=dict(arrowstyle="-", color="0.2", lw=1.3), zorder=7,
            bbox=dict(fc="white", ec="0.6", lw=0.8, boxstyle="round,pad=0.25"))
def panel(ax, objs, el, az, frame, title, ppm):
    img, ext, (R, U) = A.render(objs, el, az, frame=frame, ppm=ppm)
    ax.imshow(img, extent=ext)
    ax.axis("off")
    ax.set_title(title, fontsize=17, loc="left")
    return lambda q: np.array([np.array(q, float) @ R, np.array(q, float) @ U])
# 1: strap threaded, battery coming down
f1 = box((-100, 45), (-48, 48), (-82, 110))
pr = panel(axs[0], both + [(batt + UP, A.BATT), (strap, A.RED)], 30, 208, f1, "1  绑带先穿好，电池从上面放下去", 6.5)
a, b = pr((-46, 0, 24 + 70 - 66)), pr((-46, 0, 24 + 70 - 40))
axs[0].annotate(
    "", xy=pr((-80, 30, 30)), xytext=pr((-80, 30, 75)), arrowprops=dict(arrowstyle="-|>", color=A.RED, lw=3), zorder=8
)
p = pr((-46, 24.3, 0))
axs[0].annotate("绑带（红色）\n15 mm 宽魔术贴，约 30 cm", xy=p, xytext=(p[0] + 18, p[1] - 62), **note)
p = pr((-46, 0, 24 + 70))
axs[0].annotate("电池立着放\n30 厚 × 45 宽 × 65 高", xy=p, xytext=(p[0] - 78, p[1] + 20), **note)
# 2: seated
pr = panel(axs[1], both + [(batt, A.BATT), (strap, A.RED)], 30, 208, f1, "2  后面顶住挡块，绑带在顶上粘紧", 6.5)
p = pr((-46, 0, 25.5))
axs[1].annotate("魔术贴两头在顶上搭接、粘紧", xy=p, xytext=(p[0] - 70, p[1] + 52), **note)
p = pr((-63, 0, -36))
axs[1].annotate("后挡块", xy=p, xytext=(p[0] - 40, p[1] - 38), **note)
p = pr((-61, 0, 5))
axs[1].annotate("电池线（电源头 + 平衡线）\n朝后出来", xy=p, xytext=(p[0] - 80, p[1] - 5), **note)
# 3: straight from behind
f3 = box((-70, -20), (-58, 58), (-85, 80))
pr = panel(axs[2], both + [(batt, A.BATT), (strap, A.RED)], 4, 180, f3, "3  正后方看：绑带绕电池一整圈", 8.0)
p = pr((-46, 0, 25.5))
axs[2].annotate("过电池顶面", xy=p, xytext=(p[0] + 30, p[1] + 26), **note)
p = pr((-46, 24.4, -43))
axs[2].annotate("穿过底板两侧的槽\n（16 × 2.5 mm，左右各一个）", xy=p, xytext=(p[0] + 4, p[1] - 30), **note)
p = pr((-46, 0, -45))
axs[2].annotate("从底板下面兜过去", xy=p, xytext=(p[0] - 74, p[1] - 22), **note)
fig.suptitle("电池固定：立放在底盘的电池底板上，前有挡板、后有挡块，一条魔术贴绑带绕一圈扎紧", fontsize=20, y=0.985)
fig.text(
    0.02,
    0.03,
    "图里只画了两半底盘、电池和绑带，腿和上面的板子没画。绑带要先穿过底板的槽再放电池。",
    fontsize=14.5,
    color="0.2",
)
fig.tight_layout(rect=(0, 0.05, 1, 0.95))
fig.savefig("out/battery.png", dpi=100)
