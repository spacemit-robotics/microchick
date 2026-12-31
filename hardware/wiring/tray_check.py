"""Tray clearance checks (read-only on published meshes): K1 envelopes / plugs vs tray + shells + eyes, board
drop-in, tray drop-in
through the cap opening past the eye parts. Port numbers from the official MUSE Pi Pro drawing."""
import math
import numpy as np
from scipy.ndimage import distance_transform_edt as edt
from wlib import LINK, MAN, load_stl
from geom import Mesh
PCB, YF, XB, XF = 76.6, 45.5, -35.0, 21.0
usb = [(-26.0, "GPIO-side stack"), (-8.1, "middle stack")]
env = {}
for xc, nm in usb:
    env["USB %s body" % nm] = (xc - 7.25, xc + 7.25, 25.5, YF, PCB, PCB + 16)
    env["USB %s lower row 90deg plug (13 out)" % nm] = (
        xc - 9.25,
        xc + 9.25,
        YF,
        YF + 13,
        PCB + 0.5 - 1.5,
        PCB + 7.5 + 1.5,
    )
    env["USB %s upper row nano receiver (7 out)" % nm] = (xc - 7.0, xc + 7.0, YF, YF + 7, PCB + 8.5, PCB + 15.5)
env["RJ45 body"] = (10.8 - 8, 10.8 + 8, 24.0, YF, PCB, PCB + 13.5)
env["RJ45 debug plug (straight, 30 out)"] = (10.8 - 6, 10.8 + 6, YF, YF + 30, PCB + 1, PCB + 12.5)
env["USB-C power 90deg plug (15 out)"] = (XF, XF + 15, -31.3 - 7, -31.3 + 7, PCB - 6, PCB + 6)
env["K1 PCB"] = (XB, XF, -42.5, 42.5, 75.0, PCB)
names = [p["name"] for p in MAN["parts"] if LINK[p["name"]] == "base_link" and p["name"] != "k1_muse_pi_pro"]
meshes = {n: Mesh(load_stl(n)) for n in names}
def grid(b, s=1.0):
    xs, ys, zs = (np.arange(b[2*i] + 0.25, b[2*i+1], s) for i in range(3))
    return np.array(np.meshgrid(xs, ys, zs, indexing="ij")).reshape(3, -1).T
print("== K1 envelopes in the final position (min distance to each part within 3 mm; <0 = inside)")
for title, b in env.items():
    pts = grid(b)
    res = []
    for n, me in meshes.items():
        if not np.any((me.bmax > np.array(b[0::2]) - 3) & (me.bmin < np.array(b[1::2]) + 3)):
            continue
        d = me.dist(pts, reach=3.0).min()
        if d < 3.0:
            res.append("%s %.1f" % (n, d))
    print("  %-48s %s" % (title, ", ".join(res) if res else "clear (> 3 mm)"))
# board drop-in: vertical prism of the K1 footprint (PCB + ports) vs tray posts (2D)
tray = load_stl("head_tray")
tv = tray.reshape(-1, 3)
foot = [(XB, XF, -42.5, 42.5)] + [b[:4] for k, b in env.items() if "body" in k]
hi = tv[tv[:, 2] > 75.0]
def rect_d(p, r):
    dx = max(r[0] - p[0], 0, p[0] - r[1])
    dy = max(r[2] - p[1], 0, p[1] - r[3])
    return math.hypot(dx, dy)


dmin = min(rect_d(p, r) for p in hi[:, :2] for r in foot)
print("== board drop-in: tray above z 75 vs the K1 footprint incl. port bodies: min 2D gap %.2f mm" % dmin)
# tray drop-in from above: an obstacle vertex at height z is passed by every tray point whose final height is <= z;
# check it against the plan footprint of those tray points (rasterised per obstacle level band)
sl = load_stl("shell_lower").reshape(-1, 3)
for z0 in range(79, 97, 2):
    m = (sl[:, 2] >= z0) & (sl[:, 2] < z0 + 2)
    if m.any():
        print("  shell_lower collar z %d-%d: min radius %.1f" % (z0, z0 + 2, np.hypot(sl[m, 0] + 15, sl[m, 1]).min()))
res = 0.25
x0, y0 = tv[:, 0].min() - 3, tv[:, 1].min() - 3
W, H = int((tv[:, 0].max() + 3 - x0) / res) + 1, int((tv[:, 1].max() + 3 - y0) / res) + 1
def footprint(tris):
    img = np.zeros((W, H), bool)
    for t in tris:
        a, b, c = t[:, :2]
        lo = np.floor((np.minimum(np.minimum(a, b), c) - [x0, y0]) / res).astype(int)
        hi2 = np.ceil((np.maximum(np.maximum(a, b), c) - [x0, y0]) / res).astype(int)
        xs = x0 + res * np.arange(lo[0], hi2[0] + 1)
        ys = y0 + res * np.arange(lo[1], hi2[1] + 1)
        X, Y = np.meshgrid(xs, ys, indexing="ij")
        def s_(p, q): return (q[0] - p[0]) * (Y - p[1]) - (q[1] - p[1]) * (X - p[0])
        d1, d2, d3 = s_(a, b), s_(b, c), s_(c, a)
        img[lo[0] : hi2[0] + 1, lo[1] : hi2[1] + 1] |= ~(
            ((d1 < 0) | (d2 < 0) | (d3 < 0)) & ((d1 > 0) | (d2 > 0) | (d3 > 0))
        )
    return edt(~img) * res
bands = {}
for zc in range(68, 104, 4):     # tray triangles whose lowest point is <= zc + 4 sweep through the band zc..zc+4
    sel = tray[tray[:, :, 2].min(1) <= zc + 4]
    bands[zc] = footprint(sel)
print("== tray drop-in from above (plan gap of obstacle vertices to the tray parts that pass their height)")
for n in (
    "shell_lower",
    "eye_holder_l",
    "eye_holder_r",
    "eye_lcd_l",
    "eye_lcd_r",
    "camera",
    "battery_6s850",
    "usb_can",
):
    v = load_stl(n).reshape(-1, 3)
    v = v[v[:, 2] > 68.0]
    if len(v) == 0:
        print("  %-13s nothing above the tray bottom" % n)
        continue
    best = 99.0
    where = None
    for zc, dist in bands.items():
        m = (v[:, 2] >= zc) & (v[:, 2] < zc + 4) if zc < 100 else v[:, 2] >= zc
        w = v[m]
        if len(w) == 0:
            continue
        ix = ((w[:, 0] - x0) / res).astype(int)
        iy = ((w[:, 1] - y0) / res).astype(int)
        ok = (ix >= 0) & (ix < W) & (iy >= 0) & (iy < H)
        if not ok.any():
            continue
        d = dist[ix[ok], iy[ok]]
        i = d.argmin()
        if d[i] < best:
            best, where = d[i], w[ok][i]
    print("  %-13s min plan gap %5.2f mm %s" % (n, best, "" if where is None else "at %s" % np.round(where, 1)))
