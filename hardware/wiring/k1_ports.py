"""Approximate MUSE Pi Pro connector clearances for the reference enclosure.
Assume two stacked USB-A pairs on the GPIO side and RJ45 opposite.
The ports extend about 2.5 mm past the +y board edge."""
import numpy as np
from wlib import LINK, MAN, load_stl
from geom import Mesh
PCB_TOP, YE, XB, XF = 76.6, 42.5, -35.0, 21.0
FACE = YE + 2.5
env = {
    "USB stack (GPIO side)": (XB + 9 - 7.25, XB + 9 + 7.25, 25.5, FACE, PCB_TOP, PCB_TOP + 16),
    "USB stack (middle)":    (XB + 27 - 7.25, XB + 27 + 7.25, 25.5, FACE, PCB_TOP, PCB_TOP + 16),
    "RJ45":                  (XF - 10.25 - 8, XF - 10.25 + 8, 24.0, FACE, PCB_TOP, PCB_TOP + 13.5),
}
plugs = {}
for k in ("USB stack (GPIO side)", "USB stack (middle)"):
    x0, x1, _, _, z0, z1 = env[k]
    for row, (a, b) in (("lower", (z0 + 0.5, z0 + 7.5)), ("upper", (z0 + 8.5, z1 - 0.5))):
        plugs["%s %s, 90deg plug (13 mm)" % (k, row)] = (x0 - 2, x1 + 2, FACE, FACE + 13, a - 1.5, b + 1.5)
        plugs["%s %s, straight plug (35 mm)" % (k, row)] = (x0 + 0.5, x1 - 0.5, FACE, FACE + 35, a - 0.5, b + 0.5)
for nm, yc in (("USB-C power, front edge", -24.0),):
    plugs[nm + ", straight plug (40 mm)"] = (XF, XF + 40, yc - 6, yc + 6, PCB_TOP - 1, PCB_TOP + 6)
    plugs[nm + ", 90deg plug (15 mm)"] = (XF, XF + 15, yc - 7, yc + 7, PCB_TOP - 6, PCB_TOP + 6)
names = [p["name"] for p in MAN["parts"] if LINK[p["name"]] == "base_link" and p["name"] != "k1_muse_pi_pro"]
meshes = {n: Mesh(load_stl(n)) for n in names}
def grid(b, s=1.5):
    xs, ys, zs = (np.arange(b[2 * i] + 0.25, b[2 * i + 1], s) for i in range(3))
    return np.array(np.meshgrid(xs, ys, zs, indexing="ij")).reshape(3, -1).T
for title, b in list(env.items()) + list(plugs.items()):
    pts = grid(b)
    hits = []
    for n, me in meshes.items():
        if not np.any((me.bmax > np.array(b[0::2]) - 1) & (me.bmin < np.array(b[1::2]) + 1)):
            continue
        d = me.dist(pts, reach=3.0)
        if d.min() < 0.0:
            hits.append("%s (%d pts inside)" % (n, int((d < 0).sum())))
    print("%-55s %s" % (title, "; ".join(hits) if hits else "clear"))
