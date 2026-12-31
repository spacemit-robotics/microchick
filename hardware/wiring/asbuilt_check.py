"""Check reference enclosure clearances against cable and adapter envelopes.
Samples the mesh around the K1 USB-A plugs, IMU USB-C plug and motor adapters."""
import numpy as np
import wlib
from adapters import board
P = wlib.P
names = [p["name"] for p in wlib.MAN["parts"]]
LATER = [
    n
    for n in names
    if n.startswith(
        (
            "shell_",
            "pocket_",
            "wing_",
            "tail_hatch",
            "eye_",
            "camera",
            "beak",
            "tuft",
            "speaker",
            "buck_",
            "power_button",
            "magnet_",
            "steel_",
        )
    )
]
def samples(t, step=0.6):
    out = [t.reshape(-1, 3)]
    a, b, c = t[:, 0], t[:, 1], t[:, 2]
    area = 0.5 * np.linalg.norm(np.cross(b - a, c - a), axis=1)
    n = np.minimum(np.ceil(area / step ** 2).astype(int), 40000)
    rng = np.random.default_rng(0)
    for k in np.nonzero(n > 0)[0]:
        u = rng.random((n[k], 2))
        f = u.sum(1) > 1
        u[f] = 1 - u[f]
        out.append(a[k] + u[:, :1] * (b[k] - a[k]) + u[:, 1:] * (c[k] - a[k]))
    return np.concatenate(out)
PTS = {n: samples(wlib.load_stl(n)) for n in LATER}
def hits(b):
    x0, x1, y0, y1, z0, z1 = b
    out = []
    for n, p in PTS.items():
        m = (p[:, 0] > x0) & (p[:, 0] < x1) & (p[:, 1] > y0) & (p[:, 1] < y1) & (p[:, 2] > z0) & (p[:, 2] < z1)
        if m.any():
            out.append(n)
    return out
def max_len(mk, lo=0.0, hi=80.0):
    """Longest L with no hit for box mk(L) (bisection; assumes monotone)."""
    if hits(mk(0.5)):
        return 0.0, hits(mk(0.5))
    first = None
    for _ in range(18):
        mid = 0.5 * (lo + hi)
        h = hits(mk(mid))
        if h:
            hi, first = mid, h
        else:
            lo = mid
    return lo, first
print("reference enclosure parts:", len(LATER))
print("\nK1 USB-A ports (face at y 45.5, +y = robot's left): longest straight plug (16 x 8 mm body) before it touches")
for stack, xc in (("rear stack", 21.0 - 47.0), ("front stack", 21.0 - 29.1)):
    for row, zc in (("lower", 76.6 + 4.4), ("upper", 76.6 + 12.0)):
        L, h = max_len(lambda L: (xc - 8, xc + 8, 45.5, 45.5 + L, zc - 4, zc + 4))
        print("  %-11s %-5s row: %5.1f mm, then %s" % (stack, row, L, h))
print("\nIMU USB-C plug (IMU front face x 10, plug 12.4 x 6.5): longest straight plug + cable before it touches")
L, h = max_len(lambda L: (10.0, 10.0 + L, -6.2, 6.2, -44.25, -37.75))
print("  %5.1f mm, then %s" % (L, h))
print("\nK1 USB-C power (front edge x 21, 11.2 mm from the -y end): longest straight plug")
yc = -42.5 + 11.2
L, h = max_len(lambda L: (21.0, 21.0 + L, yc - 6.5, yc + 6.5, 76.6 - 1.0, 76.6 + 5.5))
print("  %5.1f mm, then %s" % (L, h))
print("\nadapter boards, clearance envelopes (board + 28 mm XT30 plug zone + 12 mm cable zone)")
for side, name in ((1, "left"), (-1, "right")):
    for layer, level in enumerate(("inner", "outer")):
        boxes = np.asarray(board(side, layer)).reshape(3, 3, 2)
        bounds = np.column_stack((boxes[:, :, 0].min(0), boxes[:, :, 1].max(0))).ravel()
        print("  %-12s %s" % (name + " " + level, hits(bounds) or "clear"))
print("\nspace round the mast inside the shell at z 33..52: free reach from the mast in each direction")
for name, mk in (
    ("to the rear (-x)", lambda L: (-22 - L, -22, 3, 19, 33, 52)),
    ("to the front (+x)", lambda L: (6, 6 + L, 3, 19, 33, 52)),
    ("to the left (+y)", lambda L: (-22, 6, 19, 19 + L, 33, 52)),
):
    L, h = max_len(mk)
    print("  %-18s %5.1f mm, then %s" % (name, L, h))
