"""FreeCAD generator for the microchick robot (run with freecadcmd).

All parts are built in the stand pose, world frame = params.py frame (mm).
Outputs: build/stl/<part>.stl (world frame), build/step/<part>.step,
build/cad/chick_assembly.step, build/cad/chick.FCStd, build/manifest.json.
"""
import json
import math
import os
import sys
import time

import FreeCAD as App
import Part
import MeshPart

ROOT = os.environ.get("CHICK_ROOT", os.getcwd())
sys.path.insert(0, os.path.join(ROOT, "hardware", "cad"))
import params as P  # noqa: E402

V = App.Vector
BUILD = os.path.join(ROOT, "build")
for d in ("stl", "step", "cad"):
    os.makedirs(os.path.join(BUILD, d), exist_ok=True)

# material: density g/mm^3, default infill factor
MAT = {
    "PLA": 1.24e-3, "PETG": 1.27e-3, "PA-CF": 1.20e-3, "TPU95A": 1.21e-3, "steel": 7.85e-3,
}
PARTS = []          # dicts: name, shape, link, kind, material, fill, mass_g, color
FASTENERS = []      # every screw: geometry for hardware/cad/fastener_check.py + engagement numbers
PRESS_FITS = []     # part pairs that overlap on purpose (interference fits)
FITS = []           # part pairs that touch / slide on purpose with a clearance below the path-check grid
# countersinks: 90 deg, top circle 0.2 over the largest real head; screw numbers use the whole dk range
M3_TOP, M2_TOP = P.CSK["M3"]["top"] / 2, P.CSK["M2"]["top"] / 2
M3_DK, M2_DK = P.CSK["M3"]["dk"], P.CSK["M2"]["dk"]


def csk_sink(r_top, dk):
    """How far below the countersink's top circle (radius r_top) a head of diameter dk sits."""
    return r_top - dk / 2.0


def fast(name, kind, d, L, top, axis, step, through, thread_in=None, engage=None, depth_left=None, head=None,
         tool_d=None, qty=1, note="", host=None):
    """top = centre of the head top face; axis = unit vector head -> tip; L = nominal length
    (csk: overall incl. head; socket / shoulder: under the head)."""
    FASTENERS.append(dict(name=name, kind=kind, d=d, L=L, top=[float(v) for v in top], axis=[float(v) for v in axis],
                          step=step, through=through, thread_in=thread_in, engage=engage, depth_left=depth_left,
                          head=head, tool_d=tool_d, qty=qty, note=note, host=host))


def add(name, shape, link, kind, material=None, fill=1.0, mass_g=None, color=(0.8, 0.8, 0.8)):
    shape = shape.removeSplitter() if hasattr(shape, "removeSplitter") else shape
    PARTS.append(dict(name=name, shape=shape, link=link, kind=kind, material=material,
                      fill=fill, mass_g=mass_g, color=color))
    return shape


# ------------------------------------------------------------------ helpers
def spheroid(c, r_eq, r_ax, axis=(0.0, 0.0, 1.0)):
    """Exact spheroid: half-ellipse revolved about its axis (robust booleans)."""
    el = Part.Ellipse(V(0, 0, r_ax), V(r_eq, 0, 0), V(0, 0, 0)) if r_ax >= r_eq else \
        Part.Ellipse(V(r_eq, 0, 0), V(0, 0, r_ax), V(0, 0, 0))
    # sample the x >= 0 half and rebuild as an exact arc through 3 points on the ellipse
    def on(u):
        return V(r_eq * math.sin(u), 0, r_ax * math.cos(u))
    us = [el.parameter(on(0.0)), el.parameter(on(math.pi / 2)), el.parameter(on(math.pi))]
    a0, a2 = min(us[0], us[2]), max(us[0], us[2])
    arc = Part.ArcOfEllipse(el, a0, a2)
    mid = arc.value(0.5 * (a0 + a2))
    if mid.x < 0:
        arc = Part.ArcOfEllipse(el, a2, a0 + 2 * math.pi)
    axis_line = Part.LineSegment(V(0, 0, -r_ax), V(0, 0, r_ax))
    face = Part.Face(Part.Wire(Part.__sortEdges__([arc.toShape(), axis_line.toShape()])))
    sol = face.revolve(V(0, 0, 0), V(0, 0, 1), 360)
    sol = Part.Solid(sol) if sol.ShapeType != "Solid" else sol
    a = V(*axis)
    a.normalize()
    rot = App.Rotation(V(0, 0, 1), a)
    sol.Placement = App.Placement(V(*c), rot)
    return sol


def ellipsoid(c, r):
    if abs(r[0] - r[1]) < 1e-9:
        return spheroid(c, r[0], r[2])
    raise ValueError("only spheroids are used: %s" % (r,))


def egg(k=1.0, dr=0.0):
    return ellipsoid(P.EGG_C, tuple(k * r - dr for r in P.EGG_R))


def hull2d(pts):
    pts = sorted(set((round(x, 4), round(z, 4)) for x, z in pts))
    if len(pts) < 3:
        return pts

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


def circle_pts(c, r, n=40):
    return [(c[0] + r * math.cos(2 * math.pi * i / n), c[1] + r * math.sin(2 * math.pi * i / n))
            for i in range(n)]


def prism_xz(poly, y0, y1):
    """Extrude an x-z polygon along y from y0 to y1."""
    vs = [V(x, y0, z) for x, z in poly]
    face = Part.Face(Part.makePolygon(vs + [vs[0]]))
    return face.extrude(V(0, y1 - y0, 0))


def capsule_plate(circles, y0, y1):
    """Convex hull of circles [(centre(x,z), r), ...] extruded along y."""
    pts = []
    for c, r in circles:
        pts += circle_pts(c, r, 48)
    return prism_xz(hull2d(pts), y0, y1)


def cyl_y(c_xz, r, y0, y1):
    return Part.makeCylinder(r, y1 - y0, V(c_xz[0], y0, c_xz[1]), V(0, 1, 0))


def box(x0, x1, y0, y1, z0, z1):
    return Part.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))


def replace_part(name, shape):
    for p in PARTS:
        if p["name"] == name:
            p["shape"] = shape.removeSplitter()
            return
    raise KeyError(name)


def remove_part(name):
    PARTS[:] = [p for p in PARTS if p["name"] != name]


def largest(shape, name, tol=300.0):
    sols = sorted(shape.Solids, key=lambda x: -x.Volume)
    drop = [x.Volume for x in sols[1:]]
    assert all(v < tol for v in drop), (name, drop)
    if drop:
        print(f"{name}: dropped slivers {[round(v) for v in drop]} mm3", flush=True)
    return sols[0]


def mirror_y(shape):
    return shape.mirror(V(0, 0, 0), V(0, 1, 0))


def egg_point(y, z, front=True):
    """Point on the outer egg at given y, z (front or back side) + outward normal."""
    cx, cy, cz = P.EGG_C
    ax, ay, az = P.EGG_R
    q = 1 - ((y - cy) / ay) ** 2 - ((z - cz) / az) ** 2
    x = cx + (1 if front else -1) * ax * math.sqrt(q)
    n = V((x - cx) / ax ** 2, (y - cy) / ay ** 2, (z - cz) / az ** 2)
    n.normalize()
    return V(x, y, z), n


S = P.STAND
YC = 0.5 * (P.Y_THIGH[0] + P.Y_THIGH[1])

# ------------------------------------------------------------------ shell
t0 = time.time()
outer = egg()
inner = egg(dr=P.SHELL_T)
shell = outer.cut(inner)

# leg slot: union of convex sweeps of thigh, thin link, calf top, calf bottom
N_SWEEP = int(round((P.Z_CROUCH - P.Z_EXT) / 2.0))
poses = [P.leg_pose(P.Z_CROUCH - (P.Z_CROUCH - P.Z_EXT) * i / N_SWEEP) for i in range(N_SWEEP + 1)]
assert abs(poses[0]["W"][1] - P.Z_CROUCH) < 0.01 and abs(poses[-1]["W"][1] - P.Z_EXT) < 0.01
CLR = 5.0
segs = {"thigh": ("S", "K", 15.0 + CLR, 7.0 + CLR), "link": ("U", "C", 6.0 + CLR, 6.0 + CLR),
        "calftop": ("C", "K", 7.0 + CLR, 8.0 + CLR), "calfbot": ("K", "W", 8.0 + CLR, 21.0 + 4.0)}
slot_polys = {}
for key, (a, b, ra, rb) in segs.items():
    pts = []
    for p in poses:
        pts += circle_pts(p[a], ra, 24) + circle_pts(p[b], rb, 24)
    slot_polys[key] = hull2d(pts)
slot = None
for key, poly in slot_polys.items():
    pr = prism_xz(poly, 36.0, 110.0)
    slot = pr if slot is None else slot.fuse(pr)
slot_both = slot.fuse(mirror_y(slot))
shell = shell.cut(slot_both)

# eyes
EYE_Y, EYE_Z, EYE_HOLE_R, EYE_DISP_R = 39.0, 62.0, 16.5, 18.0
eye_frames = []
for sgn in (1, -1):
    p, n = egg_point(sgn * EYE_Y, EYE_Z)
    eye_frames.append((p, n))
    hole = Part.makeCylinder(EYE_HOLE_R, 14, p - n * 7, n)
    shell = shell.cut(hole)

# beak hole, camera axis
BEAK_DIR = V(1, 0, -0.2)
BEAK_DIR.normalize()
beak_p, beak_n = egg_point(0.0, 48.0)
shell = shell.cut(Part.makeCylinder(10.0, 14, beak_p - BEAK_DIR * 7, BEAK_DIR))

# vents at the back of the head (K1 heatsink is under them)
for i in range(5):
    y = -24 + i * 12
    slot_v = box(-75, -45, y - 1.5, y + 1.5, 95, 125)
    shell = shell.cut(slot_v)

upper_cut = box(-200, 200, -200, 200, P.Z_SPLIT, 300)
shell_upper = largest(shell.common(upper_cut), "shell_upper")
shell_lower = largest(shell.cut(upper_cut), "shell_lower")
# lap lip on the lower half that slides 6 mm into the upper half
lip = egg(dr=P.SHELL_T - 0.4).cut(egg(dr=2 * P.SHELL_T)).common(box(-200, 200, -200, 200, P.Z_SPLIT - 6, P.Z_SPLIT))
lip = lip.fuse(
    egg(dr=P.SHELL_T + 0.3).cut(egg(dr=2 * P.SHELL_T)).common(box(-200, 200, -200, 200, P.Z_SPLIT, P.Z_SPLIT + 6))
)
for sol in lip.cut(slot_both).Solids:
    if sol.Volume > 300.0:
        shell_lower = shell_lower.fuse(sol)
YEL, CREAM, ORANGE, GREY, DARK = (
    (0.98, 0.86, 0.35),
    (0.99, 0.93, 0.72),
    (0.96, 0.52, 0.12),
    (0.45, 0.45, 0.47),
    (0.08, 0.08, 0.08),
)
add("shell_upper", shell_upper, "base_link", "printed", "PLA", 1.0, color=YEL)
FITS.append(("shell_upper", "shell_lower", "lap joint, 0.3 mm per side by construction"))
add("shell_lower", shell_lower, "base_link", "printed", "PLA", 1.0, color=YEL)
print("shell done %.1fs" % (time.time() - t0), flush=True)

# ------------------------------------------------------------------ wings
WING = dict(xc=-45.0, zc=18.0, ax=64.0, az=60.0)
WING_P0 = (40.0, 0.0, 10.0)


def egg_scaled(s):
    c = tuple(WING_P0[j] + s * (P.EGG_C[j] - WING_P0[j]) for j in range(3))
    return ellipsoid(c, tuple(s * r for r in P.EGG_R))


def egg_k(x, y, z):
    return math.sqrt(sum(((v - c) / r) ** 2 for v, c, r in zip((x, y, z), P.EGG_C, P.EGG_R)))


def in_wing(x, z):
    return ((x - WING["xc"]) / WING["ax"]) ** 2 + ((z - WING["zc"]) / WING["az"]) ** 2 <= 1.0


sweep_pts = []
for p in poses:
    for key, r, y in (("S", 15.0, 49.0), ("K", 7.0, 49.0), ("U", 6.0, 49.0), ("C", 6.0, 49.0), ("C", 7.0, P.Y_CALF[1]),
                      ("K", 8.0, P.Y_CALF[1]), ("K", 3.5, 60.0), ("C", 3.5, 60.0), ("U", 4.5, 50.5), ("U", 3.5, 53.5)):
        for x, z in circle_pts(p[key], r + 3.0, 36):          # 3 mm running clearance
            if in_wing(x, z):
                sweep_pts.append((x, y, z))


def s_needed(X):
    lo, hi = 1.0, 2.0
    if egg_k(*X) <= 1.0:
        return 1.0
    for _ in range(40):
        s = 0.5 * (lo + hi)
        if egg_k(*[WING_P0[j] + (X[j] - WING_P0[j]) / s for j in range(3)]) <= 1.0:
            hi = s
        else:
            lo = s
    return hi


K_IN = max(1.06, max(s_needed(X) for X in sweep_pts))
K_OUT = K_IN + 0.028
WING["p0"], WING["k_in"], WING["k_out"] = WING_P0, K_IN, K_OUT
print("wing scale about %s: in %.3f out %.3f" % (WING_P0, K_IN, K_OUT), flush=True)
wing_outline = [(WING["xc"] + WING["ax"] * math.cos(t), WING["zc"] + WING["az"] * math.sin(t))
                for t in [2 * math.pi * i / 96 for i in range(96)]]
wing_prism = prism_xz(wing_outline, 30.0, 150.0)
wing_skin = egg_scaled(K_OUT).cut(egg_scaled(K_IN)).common(wing_prism)
# three posts from the wing skin to the shell where the shell is intact (front edge)
def seg_dist(p, a, b):
    ax_, az_ = b[0] - a[0], b[1] - a[1]
    t = max(0.0, min(1.0, ((p[0] - a[0]) * ax_ + (p[1] - a[1]) * az_) / (ax_ * ax_ + az_ * az_)))
    return math.hypot(p[0] - a[0] - t * ax_, p[1] - a[1] - t * az_)


def inside(p, poly):
    c = False
    for i in range(len(poly)):
        a, b = poly[i], poly[i - 1]
        if (a[1] > p[1]) != (b[1] > p[1]) and p[0] < (b[0] - a[0]) * (p[1] - a[1]) / (b[1] - a[1]) + a[0]:
            c = not c
    return c


def slot_clear(p):
    d = 1e9
    for poly in slot_polys.values():
        if inside(p, poly):
            return -1.0
        d = min(d, min(seg_dist(p, poly[i - 1], poly[i]) for i in range(len(poly))))
    return d


cand = []
for k in (0.82, 0.65):
    for i in range(72):
        t = 2 * math.pi * i / 72
        p = (WING["xc"] + k * WING["ax"] * math.cos(t), WING["zc"] + k * WING["az"] * math.sin(t))
        if p[1] > P.Z_SPLIT + 6 or p[1] < P.Z_SPLIT - 6:      # keep posts off the shell seam
            q = 1 - ((p[0] - P.EGG_C[0]) / P.EGG_R[0]) ** 2 - ((p[1] - P.EGG_C[2]) / P.EGG_R[2]) ** 2
            if q > 0 and P.EGG_R[1] * math.sqrt(q) >= 40.0 and slot_clear(p) >= 8.0:
                cand.append(p)
assert len(cand) >= 3, cand
pick = [max(cand, key=lambda p: p[1])]
while len(pick) < 3:
    pick.append(max(cand, key=lambda p: min(math.dist(p, q) for q in pick)))
WING["posts"] = pick
print("wing posts", [(round(x, 1), round(z, 1)) for x, z in pick], flush=True)
def wing_y(k, x, z):
    """y of the wing's scaled-egg surface (scale k about WING_P0) at x, z, left side."""
    c = [WING_P0[j] + k * (P.EGG_C[j] - WING_P0[j]) for j in range(3)]
    r = [k * v for v in P.EGG_R]
    return c[1] + r[1] * math.sqrt(1 - ((x - c[0]) / r[0]) ** 2 - ((z - c[2]) / r[2]) ** 2)


def egg_y(x, z, dr=0.0):
    q = 1 - ((x - P.EGG_C[0]) / (P.EGG_R[0] - dr)) ** 2 - ((z - P.EGG_C[2]) / (P.EGG_R[2] - dr)) ** 2
    return (P.EGG_R[1] - dr) * math.sqrt(q)


# wings are screwed to the BODY from outside: a boss on the body shell under each post carries an
# M3 x 4 heat-set insert (the one insert used everywhere); the wing has a countersunk hole there (M3 csk, head flush)
WING_INS = (4.1, 5.5)         # M3 x 4 insert: hole D4.1, at least 5.5 deep
WING_R = 4.3                  # boss / wing post radius: 2.25 wall round the insert hole
wing_l = wing_skin
WING_BOSSES = None
WING_SCREWS = []


def ring(x, z, r, n=36):
    return [(x, z)] + [(x + r * math.cos(2 * math.pi * i / n), z + r * math.sin(2 * math.pi * i / n)) for i in range(n)]


for x, z in pick:
    yw_min = min(wing_y(K_IN, px, pz) for px, pz in ring(x, z, WING_R + 0.1))
    yw_max = max(wing_y(K_IN, px, pz) for px, pz in ring(x, z, WING_R + 0.1))
    yo_min = min(wing_y(K_OUT, px, pz) for px, pz in ring(x, z, 3.3))
    yo_max = max(wing_y(K_OUT, px, pz) for px, pz in ring(x, z, 3.3))
    ht = yo_min - 0.2                                     # M3 csk head top: flush on the low side of the curved skin
    yb = min(yw_min - 0.4, ht - 2.2)                      # flat boss end = flat pad face under the wing
    ye, yi = egg_y(x, z), egg_y(x, z, P.SHELL_T)
    stack = ht - yb
    L = 8.0                                               # M3 x 8 csk, the same screw as J3507 back / keel / tray / hub
    hole = max(WING_INS[1], L - stack + 1.2)              # never bottoms out, even with the smallest head
    assert L - stack >= 2.5, (x, z, stack)
    y0 = min(yi - 1.5, yb - hole - 1.0)                   # boss starts inside the shell wall (inner pad)
    root = Part.makeCone(WING_R + 2.0, WING_R, (yb - 3.0) - (ye - 1.0), V(x, ye - 1.0, z), V(0, 1, 0))   # flared root
    boss = cyl_y((x, z), WING_R, y0, yb).fuse(root).cut(cyl_y((x, z), WING_INS[0] / 2, yb - hole, yb + 1))
    WING_BOSSES = boss if WING_BOSSES is None else WING_BOSSES.fuse(boss)
    wing_l = wing_l.fuse(cyl_y((x, z), WING_R, yb, yw_max + 0.5).common(egg_scaled(K_OUT)))
    wing_l = wing_l.cut(cyl_y((x, z), 1.7, yb - 1, ht + 0.01))
    wing_l = wing_l.cut(
        Part.makeCone(1.7, M3_TOP, M3_TOP - 1.7, V(x, ht - (M3_TOP - 1.7), z), V(0, 1, 0))
    )  # top circle at ht
    wing_l = wing_l.cut(cyl_y((x, z), 3.3, ht - 0.001, yo_max + 1.0))      # tool well over the head
    t_hi, t_lo = ht - csk_sink(M3_TOP, M3_DK[1]), ht - csk_sink(M3_TOP, M3_DK[0])     # largest / smallest head
    fast("wing M3x%d csk" % L, "csk", 3.0, L, (x, t_hi, z), (0, -1, 0), "wings", ["wing_l", "shell_lower"],
         thread_in="M3x4 insert in a body boss", engage=round(min(4.0, yb - (t_hi - L)), 2),
         depth_left=round((t_lo - L) - (yb - hole), 2), head=(M3_DK[1], M3_DK[1] / 2 - 1.5), tool_d=4.0, qty=6,
         note="wing pad %.1f under the head; hole %.1f deep; boss %.1f long outside the shell" % (stack, hole, yb - ye))
    WING_SCREWS.append((x, z, yb, ht))
print(
    "wing bosses", [(round(x, 1), round(z, 1), round(yb - egg_y(x, z), 1)) for x, z, yb, ht in WING_SCREWS], flush=True
)
add("wing_l", wing_l, "base_link", "printed", "PLA", 0.9, color=YEL)
add("wing_r", mirror_y(wing_l), "base_link", "printed", "PLA", 0.9, color=YEL)

# ------------------------------------------------------------------ tuft, beak, tail
cx, cy, cz = P.EGG_C
feathers = None
for y, h, tilt in ((-14.0, 14.0, -18.0), (0.0, 20.0, 0.0), (14.0, 14.0, 18.0)):
    t = math.radians(tilt)
    f = spheroid((cx + 2.0, y, cz + P.EGG_R[2] - 5.0 + 0.6 * h), 6.5, h, (0.0, -math.sin(t), math.cos(t)))
    feathers = f if feathers is None else feathers.fuse(f)
tuft = feathers.cut(outer)
add("tuft", tuft, "base_link", "printed", "PLA", 0.5, color=YEL)

cone = Part.makeCone(10.0, 1.2, 24.0, beak_p - BEAK_DIR * 2.0, BEAK_DIR)
plug = Part.makeCylinder(9.8, 5.0, beak_p - BEAK_DIR * 4.0, BEAK_DIR)
beak = cone.cut(outer).fuse(plug)
beak = beak.cut(Part.makeCylinder(3.2, 40, beak_p - BEAK_DIR * 10, BEAK_DIR))
add("beak", beak, "base_link", "printed", "PLA", 0.6, color=ORANGE)

t = math.radians(20.0)
tail = spheroid((-99.0, 0.0, -4.0), 9.0, 17.0, (math.cos(t), 0.0, -math.sin(t)))
tail = tail.cut(outer)
add("tail", tail, "base_link", "printed", "PLA", 0.5, color=YEL)

# ------------------------------------------------------------------ fasteners (placeholders until datasheets)
M3_INSERT = (4.1, 6.7)        # heat-set insert hole (ruthex M3x5.7: hole 4.0 + print shrink, depth L+1)
M3_CLEAR = 3.4                # clearance hole
M2_CLEAR, M2_PILOT = 2.4, 1.6
MAGNET = (6.2, 3.2)           # pocket for a 6 x 3 mm magnet


def zcyl(x, y, r, z0, z1):
    return Part.makeCylinder(r, z1 - z0, V(x, y, z0), V(0, 0, 1))


def ycyl(x, z, r, y0, y1):
    return cyl_y((x, z), r, y0, y1)


def z_inner_bottom(x, y):
    rx, rz = P.EGG_R[0] - P.SHELL_T, P.EGG_R[2] - P.SHELL_T
    q = 1 - ((x - P.EGG_C[0]) / rx) ** 2 - (y / rx) ** 2
    return P.EGG_C[2] - rz * math.sqrt(q)


def keel_axis(x, y):
    """Outer egg-bottom point at (x, y), the inward skin normal, and the distance along it to the inner skin.
    Body-to-keel screws go in square to the skin so the head seats on the whole countersink."""
    cx, cy, cz = P.EGG_C
    ax, ay, az = P.EGG_R
    p = V(x, y, cz - az * math.sqrt(1 - ((x - cx) / ax) ** 2 - ((y - cy) / ay) ** 2))
    a = V(-(p.x - cx) / ax ** 2, -(p.y - cy) / ay ** 2, -(p.z - cz) / az ** 2)
    a.normalize()
    lo, hi = 0.0, 6.0
    for _ in range(50):                                   # inner skin = ellipsoid with radii - SHELL_T
        t = 0.5 * (lo + hi)
        q = p + a * t
        k = sum(((v - c) / (r - P.SHELL_T)) ** 2 for v, c, r in zip((q.x, q.y, q.z), P.EGG_C, P.EGG_R))
        lo, hi = (t, hi) if k > 1.0 else (lo, t)
    return p, a, 0.5 * (lo + hi)


def csk_hole_axis(p, a, r_top):
    """M3 countersink, top circle at p on the skin, axis a into the part; clearance hole and free air over the head."""
    h = Part.makeCylinder(M3_CLEAR / 2, 12.0, p - a * 3.0, a)
    h = h.fuse(Part.makeCylinder(r_top + 0.6, 6.0, p - a * 6.0, a))
    return h.fuse(Part.makeCone(r_top, M3_CLEAR / 2, r_top - M3_CLEAR / 2, p, a))


# IMU: Damiao DM-IMU-L1 (housing 36 x 26 x 9, 4x M2.5 threaded through the corners on 31 x 22, USB-C in the
# middle of one long side; DM-IMU-L1 mechanical drawing). Top face (the one with the hole
# markings) down on the shelf, long side along y, USB-C forward; its own axes are set in the vendor tool.
IMU_C = (-3.0, 0.0)                                       # housing centre x, y
IMU_Z = (-47.0, -38.0)                                    # shelf top .. open (PCB) side of the housing
IMU_HOLES = [(IMU_C[0] + dx, IMU_C[1] + dy) for dx in (-11.0, 11.0) for dy in (-15.5, 15.5)]

# ------------------------------------------------------------------ chassis: two mirrored halves split at y = 0,
# each printed with its y = 0 face on the bed (sleeve, arms, walls all grow straight up)
half = box(-26, 26, 0, 3, -27, 27)                        # web half = motor seat
half = half.fuse(box(-22, 8, 0, 3, 27, 68))               # mast up to the K1 tray
half = half.fuse(box(-22, 8, 0, 12, 60, 68))              # mast flange (tray screws)
half = half.fuse(cyl_y((0, 0), 27.0, 3.0, 38.0).cut(cyl_y((0, 0), 23.2, 2.0, 39.0)))
ux, uz = P.LEG_U
half = half.fuse(box(ux - 8, ux + 8, 26, P.Y_UBOSS[1], 18, uz + 8)).fuse(cyl_y((ux, uz), 8.0, 26, P.Y_UBOSS[1]))
# web from the U arm into the sleeve wall (alone, the arm met the sleeve in a 0.6 mm corner);
# x >= -30 keeps the battery bay free, y 0..34.1: from the split face (prints on the bed) to inside the pocket wall
# (34.5)
def on_r(r, deg):
    return (r * math.cos(math.radians(deg)), r * math.sin(math.radians(deg)))
U_WEB = [(-30.0, 30.0), (-30.0, 14.0), on_r(25.0, 168.0), on_r(25.0, 115.0), (ux + 8, 30.0)]
half = half.fuse(prism_xz(U_WEB, 0.0, 34.1))
floor = box(-70, -26, 0, 23, -44, -41)                   # battery floor, rear corner cut for the cap opening
floor = floor.cut(Part.Face(Part.makePolygon([V(-70.5, 9.5, -45), V(-59.5, 23.5, -45), V(-70.5, 23.5, -45),
                                              V(-70.5, 9.5, -45)])).extrude(V(0, 0, 5)))
half = half.fuse(floor)
# battery: rear stop + a 15 mm hook-and-loop strap (under the floor, up both sides of the pack, over its top)
STRAP_X = (-54.0, -38.0)
half = half.fuse(box(STRAP_X[0] - 3, STRAP_X[1] + 3, 20, 27.5, -44, -41))      # floor ear carrying the strap slot
half = half.cut(box(STRAP_X[0], STRAP_X[1], 23.0, 25.5, -45, -40))              # slot 16 x 2.5
half = half.fuse(box(-64.0, -61.5, 0, 16, -41, -26))                            # rear stop, 0.5 behind the pack
half = half.fuse(box(-30, -26, 0, 23, -44, 10))           # battery front wall
half = half.fuse(box(-24, 34, 0, 25, -50, -47))           # IMU shelf
half = half.fuse(box(-14, 14, 22, 25, -50, -24))          # shelf hanger to the sleeve
half = half.fuse(box(24, 28, 0, 25, -27, 12))             # buck / switch plate
KEEL_X = (-28.0, 18.0)
KEEL_HOLE = 7.5  # M3 x 5.7 insert hole along the screw axis, from the inner skin
keel = box(-33, 23, 0, 3, -100, -47)
for x in KEEL_X:                                          # screw bosses down to the shell
    zb = z_inner_bottom(x, 7.0)
    kp, ka, kt = keel_axis(x, 7.0)
    keel = keel.fuse(box(x - 5, x + 5, 0, 12, zb - 5, zb + 12))
    keel = keel.fuse(Part.makeCylinder(5.0, KEEL_HOLE + 3.0, kp + ka * (kt - 0.5), ka))   # boss along the screw axis
# only the screw bosses bear on the skin (0.05 off it: no coincident faces); the plate stays 0.5 clear, so support
# marks on the inside of the printed belly matter at the four boss pads only
pads = None
for x in KEEL_X:
    zb = z_inner_bottom(x, 7.0)
    kp, ka, kt = keel_axis(x, 7.0)
    pad = box(x - 5, x + 5, 0, 12, zb - 5, zb + 12).fuse(
        Part.makeCylinder(5.0, KEEL_HOLE + 3.0, kp + ka * (kt - 0.5), ka)
    )
    pads = pad if pads is None else pads.fuse(pad)
half = half.fuse(keel.common(egg(dr=P.SHELL_T + 0.5))).fuse(pads.common(egg(dr=P.SHELL_T + 0.05)))
# holes
half = half.cut(cyl_y((0, 0), 23.2, 3.0, 60))             # motor bore (web stays solid)
J_RECESS = 0.8  # countersink top 0.8 under the split face: any real head keeps >= 2.5 thread and ~1 mm to the bottom
for i in range(4):                                        # J3507 back face: 4x M3 on D41 at 45 deg, csk from y = 0
    a = math.pi / 4 + i * math.pi / 2
    x, z = 20.5 * math.cos(a), 20.5 * math.sin(a)
    half = half.cut(ycyl(x, z, 1.7, -1, 4)).cut(ycyl(x, z, M3_TOP, -1, J_RECESS))
    half = half.cut(Part.makeCone(M3_TOP, 1.7, M3_TOP - 1.7, V(x, J_RECESS - 0.001, z), V(0, 1, 0)))
    t_hi, t_lo = J_RECESS + csk_sink(M3_TOP, M3_DK[1]), J_RECESS + csk_sink(M3_TOP, M3_DK[0])
    th0 = P.Y_MOTOR[0] + P.J3507_BACK["relief"]
    fast("J3507 back M3x8 csk", "csk", 3.0, 8.0, (x, t_hi, z), (0, 1, 0), "chassis halves", ["chassis_l", "j3507_l"],
         thread_in="J3507 back face M3 x 4 behind a 3.2 relief",
         engage=round(min(t_hi + 8.0, th0 + P.J3507_BACK["thread"]) - th0, 2),
         depth_left=round(P.Y_MOTOR[0] + P.J3507_BACK["drill"] - (t_lo + 8.0), 2), head=(M3_DK[1], M3_DK[1] / 2 - 1.5),
         tool_d=4.0, qty=8, note="from the split face before joining the halves")
half = half.cut(box(-11, 11, 3, 14, -28.5, -19))  # window under the J3507 connector flat (SH1.0 plugs face down)
half = half.cut(cyl_y((ux, uz), 2.05, 26, 60))            # U shoulder screw: insert at the boss face
half = half.cut(cyl_y((ux, uz), 2.05, P.Y_UBOSS[1] - 7.0, P.Y_UBOSS[1] + 1))
for x in KEEL_X:
    kp, ka, kt = keel_axis(x, 7.0)
    half = half.cut(Part.makeCylinder(M3_INSERT[0] / 2, KEEL_HOLE + 1.0, kp + ka * (kt - 1.0), ka))
for x, y in IMU_HOLES:                                     # DM-IMU-L1: M2.5 from below into the housing threads
    if y > 0:
        half = half.cut(zcyl(x, y, 1.45, -52, -45))
for x in (-15.0, 1.0):                                    # tray screws into the mast flange
    half = half.cut(zcyl(x, 7.0, M3_INSERT[0] / 2, 68 - M3_INSERT[1], 69))
# halves joined by 5x M3 x 10 socket screws: heads on the left web (y = 3 face), hex nuts in traps on the right half
HALF_BOLTS = [(22.0, 22.0), (20.3, -24.6), (-22.0, -22.0), (-7.0, 50.0), (-5.0, -70.0)]   # all reachable along y
for x, z in HALF_BOLTS:
    half = half.cut(ycyl(x, z, M3_CLEAR / 2, -10, 10))
CHASSIS_HALF = half
right = mirror_y(half)
NUT_AF, NUT_T = 5.5, 2.4
for x, z in HALF_BOLTS:
    right = right.fuse(ycyl(x, z, 4.6, -6.0, -2.9))
    rc = (NUT_AF / 2 + 0.15) / math.cos(math.pi / 6)
    hexp = Part.makePolygon(
        [V(x + rc * math.cos(a), -6.01, z + rc * math.sin(a)) for a in [i * math.pi / 3 for i in range(7)]]
    )
    right = right.cut(Part.Face(hexp).extrude(V(0, NUT_T + 0.2, 0)))
    right = right.cut(ycyl(x, z, M3_CLEAR / 2, -10, 10))
    fast("chassis M3x10 socket + hex nut", "socket", 3.0, 10.0, (x, 6.0, z), (0, -1, 0), "join halves",
         ["chassis_l", "chassis_r"], thread_in="M3 hex nut in a trap, right half", engage=NUT_T, depth_left=None,
         head=(5.5, 3.0), tool_d=3.0, qty=1, note="tip %.1f mm past the nut" % ((10.0 - 3.0) - 3.41 - NUT_T))
add("chassis_l", half, "base_link", "printed", "PLA", 0.55, color=(0.3, 0.3, 0.32))
add("chassis_r", right, "base_link", "printed", "PLA", 0.55, color=(0.3, 0.3, 0.32))
chassis = half.fuse(right)

# lower shell: 4 countersunk M3 screws into the keel bosses, a push-switch hole, a charge hatch under the tail
for x in KEEL_X:
    for yy in (7.0, -7.0):
        kp, ka, kt = keel_axis(x, yy)
        shell_lower = shell_lower.cut(csk_hole_axis(kp, ka, M3_TOP))
        t_hi, t_lo = csk_sink(M3_TOP, M3_DK[1]), csk_sink(M3_TOP, M3_DK[0])     # largest / smallest head
        fast("body to keel M3x8 csk", "csk", 3.0, 8.0, kp + ka * t_hi, ka, "body",
             ["shell_lower", "chassis_l" if yy > 0 else "chassis_r"], thread_in="M3x4 insert in the keel boss",
             engage=round(min(t_hi + 8.0, kt + 4.0) - kt, 2), depth_left=round(kt + KEEL_HOLE - (t_lo + 8.0), 2),
             head=(M3_DK[1], M3_DK[1] / 2 - 1.5), tool_d=4.0, qty=1, note="square to the skin")
# power: MOS electronic switch (in the front electronics block) worked by a D8 momentary button in the belly
BTN = (-15.0, -14.0)
BTN_Z = z_inner_bottom(*BTN)
BTN_SEAT = BTN_Z + 2.2
shell_lower = shell_lower.fuse(zcyl(BTN[0], BTN[1], 6.5, BTN_Z - 1.0, BTN_SEAT).common(egg()))   # flat seat inside
shell_lower = shell_lower.cut(zcyl(BTN[0], BTN[1], 4.1, BTN_Z - 10, BTN_Z + 4))
HATCH = dict(z0=-30.0, z1=12.0, y=18.0)                   # rear opening for XT30 + balance lead
hatch_cut = box(-140, -60, -HATCH["y"], HATCH["y"], HATCH["z0"], HATCH["z1"]).cut(inner)
shell_lower = shell_lower.cut(hatch_cut)
print("lower shell fasteners done", flush=True)

# pocket walls (one per side): flat 1.5 mm plates at y 34.5..36 over the slot outline,
# clipped to the shell and cut around the chassis
def shrink_convex(poly, d):
    n = len(poly)
    area = sum(poly[i][0] * poly[(i + 1) % n][1] - poly[(i + 1) % n][0] * poly[i][1] for i in range(n))
    sg = 1.0 if area > 0 else -1.0
    lines = []
    for i in range(n):
        a, b = poly[i], poly[(i + 1) % n]
        ex, ez = b[0] - a[0], b[1] - a[1]
        ln = math.hypot(ex, ez)
        if ln < 1e-6:
            continue
        nx, nz = -ez / ln * sg, ex / ln * sg
        lines.append(((a[0] + nx * d, a[1] + nz * d), (ex, ez)))
    out = []
    for i in range(len(lines)):
        (p1, d1), (p2, d2) = lines[i - 1], lines[i]
        den = d1[0] * d2[1] - d1[1] * d2[0]
        if abs(den) < 1e-9 * math.hypot(*d1) * math.hypot(*d2):
            out.append(p2)
            continue
        t = ((p2[0] - p1[0]) * d2[1] - (p2[1] - p1[1]) * d2[0]) / den
        out.append((p1[0] + d1[0] * t, p1[1] + d1[1] * t))
    return out


outline = None
for poly in slot_polys.values():
    pr = prism_xz(shrink_convex(poly, 0.4), 34.5, 36.0)
    outline = pr if outline is None else outline.fuse(pr)
inner_36 = egg(dr=P.SHELL_T + 0.4)
inner_36.translate(V(0, 34.5 - 36.0, 0))  # its y = 34.5 section = the shell's y = 36 section: slides in along -y
pocket = outline.common(inner_36).cut(chassis).cut(cyl_y((0, 0), 27.5, 0, 60))
pocket = pocket.cut(box(ux - 8.4, ux + 8.4, 20, 60, 17.6, uz + 8.4)).cut(cyl_y((ux, uz), 8.4, 20, 60))
pocket = pocket.cut(shell_lower).cut(shell_upper)
CABLE_HOLE = (-50.0, 12.0)
pocket = pocket.cut(cyl_y(CABLE_HOLE, 5.0, 30, 40))
pieces = sorted([x for x in pocket.Solids if x.Volume > 300.0], key=lambda x: -x.Volume)
print("pocket wall pieces", [round(x.Volume) for x in pieces], flush=True)
for i, pc in enumerate(pieces):           # the U-pivot arm splits the wall; each piece is its own plate
    sfx = "" if i == 0 else "_%d" % (i + 1)
    add("pocket_l" + sfx, pc, "base_link", "printed", "PLA", 1.0, color=(0.93, 0.80, 0.30))
    add("pocket_r" + sfx, mirror_y(pc), "base_link", "printed", "PLA", 1.0, color=(0.93, 0.80, 0.30))

# head tray for K1 on the mast; four posts carry magnets that hold the head shell
tray = box(-37, 23, -51, 51, 68, 71)
for sy in (1, -1):                                        # front corners cut: the tray goes in through the cap opening
    tri = Part.Face(Part.makePolygon([V(7.29, sy * 51.5, 66), V(23.5, sy * 51.5, 66), V(23.5, sy * 40.15, 66),
                                      V(7.29, sy * 51.5, 66)]))
    tray = tray.cut(tri.extrude(V(0, 0, 7)))
# The two +y posts clear the USB stacks. One sits behind the GPIO header
# and the other beside the Ethernet connector, inside the 57.5 mm collar.
TRAY_POSTS = ((-41.5, 38.0), (-30.0, -48.6), (26.6, 28.0), (-3.0, -48.6))
TRAY_BRIDGES = (((-41.5, 38.0), (-41.5, -36.0)), ((26.6, 28.0), (20.0, 26.6)))   # plate to the two corner posts
def z_inner_top(x, y):
    rx, rz = P.EGG_R[0] - P.SHELL_T, P.EGG_R[2] - P.SHELL_T
    return P.EGG_C[2] + rz * math.sqrt(1 - ((x - P.EGG_C[0]) / rx) ** 2 - (y / rx) ** 2)


POST_R = 4.6                  # 1.5 mm walls round the D6.2 magnet pockets (tray post and cap seat)
for (x, y), (bx0, bx1) in TRAY_BRIDGES:                # 3 mm bridge as wide as the post + 1.5 each side
    tray = tray.fuse(box(min(bx0, bx1), max(bx0, bx1), y - POST_R - 1.5, y + POST_R + 1.5, 68.0, 71.0))
HEAD_MAG, CAP_SEATS = [], None
for x, y in TRAY_POSTS:
    zs = (
        min(
            z_inner_top(x + POST_R * math.cos(a), y + POST_R * math.sin(a))
            for a in [i * math.pi / 12 for i in range(24)]
        )
        - 0.8
    )
    zb = zs - MAGNET[1]                                   # flat underside of the cap seat; pocket roof at zs
    seat = zcyl(x, y, POST_R, zb, zb + 40.0).common(egg()).cut(zcyl(x, y, MAGNET[0] / 2, zb - 1.0, zs))
    CAP_SEATS = seat if CAP_SEATS is None else CAP_SEATS.fuse(seat)
    top = zb - 0.3                                        # post top 0.3 under the seat
    HEAD_MAG.append((x, y, zs - 3.0, zs, top))
    tray = tray.fuse(zcyl(x, y, POST_R, 68.0, top))       # from the tray underside: the post base is its own lobe
    tray = tray.cut(zcyl(x, y, MAGNET[0] / 2, top - MAGNET[1], top + 1))
shell_upper = shell_upper.fuse(CAP_SEATS)
for x in (-15.0, 1.0):
    for yy in (7.0, -7.0):
        tray = tray.cut(zcyl(x, yy, M3_CLEAR / 2, 60, 80))
        t_hi, t_lo = 71.0 - csk_sink(M3_TOP, M3_DK[1]), 71.0 - csk_sink(M3_TOP, M3_DK[0])
        fast(
            "tray to mast M3x8 csk",
            "csk",
            3.0,
            8.0,
            (x, yy, t_hi),
            (0, 0, -1),
            "head tray",
            ["head_tray", "chassis_l" if yy > 0 else "chassis_r"],
            thread_in="M3x4 insert in the mast flange",
            engage=round(68.0 - max(t_hi - 8.0, 68.0 - 4.0), 2),
            depth_left=round((t_lo - 8.0) - (68.0 - M3_INSERT[1]), 2),
            head=(M3_DK[1], M3_DK[1] / 2 - 1.5),
            tool_d=4.0,
            qty=1,
        )
        tray = tray.cut(
            Part.makeCone(
                M3_CLEAR / 2, M3_TOP, M3_TOP - M3_CLEAR / 2, V(x, yy, 71 - (M3_TOP - M3_CLEAR / 2)), V(0, 0, 1)
            )
        )
K1_HOLES = [(x, y) for x in (-31.5, 17.5) for y in (-39.0, 19.0)]   # MUSE Pi Pro, RPi pattern 58 x 49
for x, y in K1_HOLES:
    tray = tray.fuse(zcyl(x, y, 3.0, 71.0, 75.0)).cut(zcyl(x, y, 1.1, 68.5, 75.5))
add("head_tray", tray, "base_link", "printed", "PLA", 0.6, color=(0.3, 0.3, 0.32))
# magnets: one pressed up to the roof of each cap seat, one flush in each post top (0.5 mm air between them)
for i, (x, y, z0, z1, top) in enumerate(HEAD_MAG):
    add("magnet_head_%d" % i, zcyl(x, y, 3.0, z0, z1), "base_link", "purchased", mass_g=0.65, color=(0.6, 0.6, 0.65))
    add("magnet_post_%d" % i, zcyl(x, y, 3.0, top - 3.0, top), "base_link", "purchased", mass_g=0.65,
        color=(0.6, 0.6, 0.65))
# wing bosses belong to the body shell (inserts pressed in from outside, wings screwed on from outside)
assert all(z < P.Z_SPLIT - 6 for x, z in WING["posts"])
shell_lower = shell_lower.fuse(WING_BOSSES).fuse(mirror_y(WING_BOSSES))

# rear hatch (charge leads) closed by a cover that carries the tail; hooks at the top, magnet at the bottom
patch = outer.cut(inner).common(
    box(-140, -60, -HATCH["y"] + 0.3, HATCH["y"] - 0.3, HATCH["z0"] + 0.3, HATCH["z1"] - 0.3)
)
hook = (
    egg(dr=P.SHELL_T + 0.2)
    .cut(egg(dr=P.SHELL_T + 2.2))
    .common(box(-140, -60, -10, 10, HATCH["z1"] - 4.0, HATCH["z1"] + 4.0))
)
hook = hook.fuse(
    egg(dr=1.0).cut(egg(dr=P.SHELL_T + 2.2)).common(box(-140, -60, -10, 10, HATCH["z1"] - 4.0, HATCH["z1"] - 0.3))
)
tail_shape = [p for p in PARTS if p["name"] == "tail"][0]["shape"]
hatch = patch.fuse(hook).fuse(tail_shape)
remove_part("tail")
add("tail_hatch", hatch, "base_link", "printed", "PLA", 0.8, color=YEL)
ledge = (
    egg(dr=P.SHELL_T)
    .cut(egg(dr=P.SHELL_T + 5.0))
    .common(box(-140, -60, -12, 12, HATCH["z0"] - 4.0, HATCH["z0"] + 10.0))
)
zb = HATCH["z0"] + 3.0                                    # the D6 disc on the hatch stays above the hatch's lower edge
xs, _ = egg_point(0.0, zb, front=False)
nrm = egg_point(0.0, zb, front=False)[1]
mag_at = xs - nrm * (P.SHELL_T + 0.6)                     # magnet face 0.6 mm behind the hatch skin
# pocket open towards the hatch: the magnet is pressed in through the hatch opening, and the 0.6 mm mouth
# takes the D6 x 0.5 steel disc glued to the inside of the hatch
# 0.3 outside the ledge + 0.6 mouth + 0.1 to the magnet + 3.0 magnet + 0.05 under it (pressed to the bottom)
ledge = ledge.cut(Part.makeCylinder(MAGNET[0] / 2, 0.9 + 0.1 + 3.0 + 0.05, mag_at + nrm * 0.9, -nrm))
shell_lower = shell_lower.fuse(ledge)
add("magnet_hatch", Part.makeCylinder(3.0, 3.0, mag_at - nrm * 0.1, -nrm), "base_link", "purchased",
    mass_g=0.65, color=(0.6, 0.6, 0.65))
add("steel_disc_hatch", Part.makeCylinder(3.0, 0.5, mag_at + nrm * 0.5, -nrm), "base_link", "purchased",
    mass_g=0.11, color=(0.45, 0.45, 0.5))
replace_part("shell_upper", shell_upper)
replace_part("shell_lower", shell_lower)
print("body parts done %.1fs" % (time.time() - t0), flush=True)

# ------------------------------------------------------------------ purchased (body)
def frame_matrix(o, n, up=V(0, 0, 1)):
    """Matrix taking local (x, y, z) to world with z = n and x pointing as close to 'up' as possible."""
    n = V(n)
    n.normalize()
    u = up - n * up.dot(n)
    u.normalize()
    w = n.cross(u)
    m = App.Matrix(u.x, w.x, n.x, o.x, u.y, w.y, n.y, o.y, u.z, w.z, n.z, o.z, 0, 0, 0, 1)
    return m


def placed(shape, m):
    sh = shape.copy()
    sh.transformShape(m)
    return sh


for sgn, tag in ((1, "l"), (-1, "r")):
    def side(shape):
        return shape if sgn > 0 else mirror_y(shape)
    body = cyl_y((0, 0), P.J3507["d"] / 2, P.Y_MOTOR[0], P.Y_MOTOR[1] - 1.0).fuse(
        cyl_y((0, 0), 15.0, P.Y_MOTOR[1] - 1.0, P.Y_MOTOR[1]))          # D30 x 1.0 output step
    body = body.cut(box(-24, 24, P.Y_MOTOR[0] - 1, P.Y_MOTOR[0] + 3.2, -24, -19))   # SH1.0 connector flat, clocked down
    add(f"j3507_{tag}", side(body), "base_link", "purchased", mass_g=P.J3507["mass"], color=(0.15, 0.15, 0.17))
    add(f"j3507_plug_{tag}", side(box(-8.5, 8.5, P.Y_MOTOR[0] + 0.2, P.Y_MOTOR[0] + 3.0, -25.0, -19.0)), "base_link",
        "purchased", mass_g=1.0, color=(0.9, 0.9, 0.85))                 # two SH1.0 plugs + wire bend, envelope
add("battery_6s850", box(-61, -31, -22.5, 22.5, -41, 24), "base_link", "purchased", mass_g=150,
    color=(0.2, 0.35, 0.8))                                              # GNB 6S 850 80C 65 x 30 x 45
strap = box(STRAP_X[0] + 0.5, STRAP_X[1] - 0.5, -24.8, 24.8, 24.0, 25.5)                    # over the top
strap = strap.fuse(box(STRAP_X[0] + 0.5, STRAP_X[1] - 0.5, -24.8, 24.8, -45.6, -44.1))    # under the floor
for sg in (1, -1):                                                                          # up the sides, in the slots
    strap = strap.fuse(box(STRAP_X[0] + 0.5, STRAP_X[1] - 0.5, *sorted((sg * 23.4, sg * 24.8)), -45.6, 25.5))
add("battery_strap", strap, "base_link", "purchased", mass_g=3.0, color=(0.12, 0.12, 0.12))
imu = box(IMU_C[0] - 13.0, IMU_C[0] + 13.0, IMU_C[1] - 18.0, IMU_C[1] + 18.0, *IMU_Z)
for x, y in IMU_HOLES:
    imu = imu.cut(zcyl(x, y, 1.025, IMU_Z[0] - 1.0, IMU_Z[1] + 1.0))                 # M2.5 tap drill 2.05
add("imu_dm_l1", imu, "base_link", "purchased", mass_g=11.5, color=(0.12, 0.12, 0.12))
# straight USB-C plug with strain relief (12.4 x 6.5 x 23 envelope); receptacle centre taken 3 mm above the PCB edge
add("usb_c_imu_plug", box(IMU_C[0] + 13.0, IMU_C[0] + 36.0, -6.2, 6.2, -44.25, -37.75), "base_link", "purchased",
    mass_g=4.0, color=(0.05, 0.05, 0.05))
for x, y in IMU_HOLES:
    fast("IMU M2.5x6 pan", "pan", 2.5, 6.0, (x, y, -51.75), (0, 0, 1), "chassis fit-out",
         ["chassis_l" if y > 0 else "chassis_r", "imu_dm_l1"], thread_in="M2.5 thread through the IMU housing corner",
         engage=round(6.0 - 3.0, 2), depth_left=round((IMU_Z[1] - IMU_Z[0]) - 3.0, 2), head=(5.0, 1.75), tool_d=4.0,
         qty=1, note="from below the shelf into the IMU housing (9 mm of thread)")
# USB to CAN: Damiao DM-USB2CAN (39 x 18, CDC serial -> /dev/ttyACM0; the Bianbu K1 kernel has no gs_usb / slcan),
# height taken as 10; taped under the right half of the head tray (before the tray goes on), 2 mm off the mast
# flange and the pocket wall, short USB lead up to the K1, CAN pair down the mast
add("usb_can", box(-30.0, 9.0, -32.0, -14.0, 57.8, 67.8), "base_link", "purchased", mass_g=8.0, color=(0.1, 0.3, 0.6))
add("buck_switch_xt30", box(28, 45, -24, 24, -25, 5), "base_link", "purchased", mass_g=45, color=(0.6, 0.2, 0.2))
btn = zcyl(BTN[0], BTN[1], 3.9, BTN_Z - P.SHELL_T - 1.5, BTN_SEAT + 12.0)          # D8 momentary, ~14 long
btn = btn.fuse(zcyl(BTN[0], BTN[1], 5.5, BTN_SEAT, BTN_SEAT + 2.0))                    # panel nut on the inner seat
add("power_button", btn, "base_link", "purchased", mass_g=3.0, color=(0.8, 0.1, 0.1))
k1 = box(-35, 21, -42.5, 42.5, 75, 76.6).fuse(box(-33, 19, -40.5, 40.5, 76.6, 97))
for x, y in K1_HOLES:
    k1 = k1.cut(zcyl(x, y, 1.4, 74, 98)).cut(zcyl(x, y, 3.0, 76.6, 98))
# ports past the +y PCB edge (official MUSE Pi Pro drawing: centres 47 / 29.1 / 10.2 mm from the front edge,
# faces 3 mm past the PCB). Include the connector bodies in tray-post clearance checks.
for xc in (21.0 - 47.0, 21.0 - 29.1):
    k1 = k1.fuse(box(xc - 7.25, xc + 7.25, 25.5, 45.5, 76.6, 92.6))           # dual USB-A stack, 16 high
k1 = k1.fuse(box(21.0 - 10.2 - 8.0, 21.0 - 10.2 + 8.0, 24.0, 45.5, 76.6, 90.1))  # RJ45, 13.5 high
for x, y in K1_HOLES:
    fast(
        "K1 M2.5x6 pan",
        "pan",
        2.5,
        6.0,
        (x, y, 76.6 + 1.6),
        (0, 0, -1),
        "K1",
        ["k1_muse_pi_pro", "head_tray"],
        host="head_tray",
        thread_in="D2.2 pilot in the tray standoff",
        engage=round(75.0 - (76.6 - 6.0), 2),
        depth_left=round(76.6 - 6.0 - 68.5, 2),
        head=(4.5, 1.6),
        tool_d=4.0,
        qty=1,
    )
add("k1_muse_pi_pro", k1, "base_link", "purchased", mass_g=60, color=(0.1, 0.4, 0.1))
add(
    "speaker_mic", box(-18, 6, 4, 24, -62.5, -52.5), "base_link", "purchased", mass_g=20, color=(0.2, 0.2, 0.2)
)  # under the IMU screw heads

# eyes: Waveshare 1.28" round LCD (D37.5 board + 14.28 x 3.59 tab, active D32.4; thickness taken as 5)
LCD_R, LCD_T, HOLD_R = 18.75, 5.0, 21.5
for (p, n), tag in zip(eye_frames, ("l", "r")):
    n = V(n)
    def rim_ok(t):
        m = frame_matrix(p - n * t, n)
        for i in range(36):
            a = 2 * math.pi * i / 36
            q = m.multVec(V((LCD_R + 0.3) * math.cos(a), (LCD_R + 0.3) * math.sin(a), 0))
            if egg_k(q.x, q.y, q.z) > 1.0 - (P.SHELL_T + 0.2) / P.EGG_R[0]:
                return False
        return True
    lo, hi = 0.0, 20.0
    for _ in range(30):
        mid = 0.5 * (lo + hi)
        lo, hi = (lo, mid) if rim_ok(mid) else (mid, hi)
    m = frame_matrix(p - n * hi, n)                       # local z = outward normal, local x = up
    lcd = Part.makeCylinder(LCD_R, LCD_T, V(0, 0, -LCD_T))
    lcd = lcd.fuse(box(-LCD_R - 3.59, -LCD_R + 2, -7.14, 7.14, -LCD_T, -LCD_T + 1.6))   # tab, pointing down
    add(f"eye_lcd_{tag}", placed(lcd, m), "base_link", "purchased", mass_g=15, color=DARK)
    ring = Part.makeCylinder(HOLD_R, LCD_T + 8.0, V(0, 0, -LCD_T - 1.5)).cut(
        Part.makeCylinder(LCD_R + 0.2, 20, V(0, 0, -LCD_T))
    )
    ring = ring.cut(box(-LCD_R - 6, -LCD_R + 4, -7.5, 7.5, -LCD_T - 0.01, 10))           # tab notch
    ring = ring.cut(box(-LCD_R + 2, -LCD_R + 8, -6, 6, -LCD_T - 3, -LCD_T + 0.01))        # cable slot in the back
    hold = placed(ring, m).common(egg(dr=P.SHELL_T))
    hold = largest(hold, "eye_holder_" + tag, tol=200.0)
    add(f"eye_holder_{tag}", hold, "base_link", "printed", "PLA", 1.0, color=(0.3, 0.3, 0.32))
    print("eye %s: LCD face %.1f mm behind the outer surface" % (tag, hi), flush=True)
cam_c = beak_p - BEAK_DIR * 10.0
cam = box(-5, 5, -5, 5, -5, 5)
cam.translate(cam_c)
add("camera", cam, "base_link", "purchased", mass_g=5, color=DARK)

# ------------------------------------------------------------------ legs
HOLE_R = 2.05         # bore for a D4 shoulder (prints ~0.25 small: ream with a 4.1 drill)
INS4 = (2.05, 5.0)    # M3 x 4 short insert: hole D4.1, depth 5 (thigh / link are 6 mm thick)
SH = P.SHOULDER
W_DIR = (S["K"][0] - S["W"][0], S["K"][1] - S["W"][1])
W_DIR = (W_DIR[0] / math.hypot(*W_DIR), W_DIR[1] / math.hypot(*W_DIR))   # H3510 connector window faces the knee
W_PHI = math.atan2(W_DIR[1], W_DIR[0])
H_HOLES = [(S["W"][0] + 18.0 * math.cos(W_PHI + a), S["W"][1] + 18.0 * math.sin(W_PHI + a))
           for a in (math.pi / 4, 3 * math.pi / 4, -3 * math.pi / 4, -math.pi / 4)]
print("H3510 clocking: window at %.1f deg (towards K)" % math.degrees(W_PHI), flush=True)
for sgn, tag in ((1, "l"), (-1, "r")):
    def side(shape):
        return shape if sgn > 0 else mirror_y(shape)
    # thigh: bolted to the J3507 output (6x M3 on D24), screws from the outer face in counterbores
    th = capsule_plate([(S["S"], 15.5), (S["K"], 7.0)], *P.Y_THIGH)   # polygon end stays inside the hub circle
    th = th.fuse(cyl_y(S["S"], 16.5, P.Y_MOTOR[1], P.Y_THIGH[1]))
    th = th.cut(cyl_y(S["K"], 1.6, 0, 100)).cut(cyl_y(S["K"], INS4[0], P.Y_THIGH[1] - INS4[1], P.Y_THIGH[1] + 1))
    th = th.cut(cyl_y(S["S"], 4.6, 0, 100))                                # D9 centre of the flange
    for i in range(6):
        a = i * math.pi / 3
        c = (S["S"][0] + 12.0 * math.cos(a), S["S"][1] + 12.0 * math.sin(a))
        th = th.cut(cyl_y(c, 1.7, 0, 100)).cut(cyl_y(c, 3.1, P.Y_THIGH[1] - 3.2, 100))
        if sgn > 0:
            seat = P.Y_THIGH[1] - 3.2
            fast("thigh to J3507 M3x8 socket", "socket", 3.0, 8.0, (c[0], seat + 3.0, c[1]), (0, -1, 0), "legs",
                 ["thigh_l", "j3507_l"], thread_in="J3507 output M3 x 5", engage=round(P.Y_MOTOR[1] - (seat - 8.0), 2),
                 depth_left=round((seat - 8.0) - (P.Y_MOTOR[1] - P.J3507_OUT["thread"]), 2), head=(5.5, 3.0),
                 tool_d=3.0, qty=12)
    add(f"thigh_{tag}", side(th), f"thigh_{tag}", "printed", "PLA", 1.0, color=ORANGE)

    lk = capsule_plate([(S["U"], 6.0), (S["C"], 6.0)], *P.Y_THIGH)
    lk = lk.cut(cyl_y(S["U"], HOLE_R, 0, 100))
    lk = lk.cut(cyl_y(S["C"], 1.6, 0, 100)).cut(cyl_y(S["C"], INS4[0], P.Y_THIGH[1] - INS4[1], P.Y_THIGH[1] + 1))
    add(f"link_{tag}", side(lk), f"link_{tag}", "printed", "PLA", 1.0, color=ORANGE)

    # calf: shoulder screws for K and C thread into short inserts; H3510 fixed side (4x M3 on D36, D20 spigot)
    cf = capsule_plate([(S["C"], 7.0), (S["K"], 8.0)], *P.Y_CALF)
    cf = cf.fuse(capsule_plate([(S["K"], 8.0), (S["W"], 10.0)], *P.Y_CALF))
    cf = cf.fuse(cyl_y(S["W"], 22.5, *P.Y_CALF))
    cf = cf.fuse(cyl_y(S["W"], 22.5, P.Y_CALF[1] - 1.0, P.Y_WMOTOR[0]))     # spacer to the H3510
    for key in ("C", "K"):                                              # calf turns on the D4 shoulders
        cf = cf.cut(cyl_y(S[key], HOLE_R, 0, 100))
    cf = cf.cut(cyl_y(S["W"], 10.1, P.Y_WMOTOR[0] - 1.6, P.Y_WMOTOR[0] + 1))  # spigot pocket
    cf = cf.cut(cyl_y(S["W"], 4.0, 0, 100))
    h_start = P.Y_WMOTOR[0] + P.H3510_FIX["start"]
    for c in H_HOLES:                                                  # 4x M3 into the H3510 fixed face
        cf = cf.cut(cyl_y(c, 1.7, 0, 100)).cut(cyl_y(c, 3.1, P.Y_CALF[0] - 1, P.Y_CALF[0] + 3.2))
        if sgn > 0:
            seat = P.Y_CALF[0] + 3.2
            fast(
                "calf to H3510 M3x10 socket",
                "socket",
                3.0,
                10.0,
                (c[0], seat - 3.0, c[1]),
                (0, 1, 0),
                "wheel module",
                ["calf_l", "h3510_stator_l"],
                thread_in="H3510 fixed face M3 x 4 (starts 1.6 in)",
                engage=round(seat + 10.0 - h_start, 2),
                depth_left=round(h_start + P.H3510_FIX["thread"] - seat - 10.0, 2),
                head=(5.5, 3.0),
                tool_d=3.0,
                qty=8,
                note="before the calf goes on the leg",
            )
    add(f"calf_{tag}", side(cf), f"calf_{tag}", "printed", "PLA", 1.0, color=ORANGE)

    # D4 x 8 shoulder screws, M3 x 4 thread, head D7 x 3: U fixed in the chassis boss; K, C clamped in the calf
    steel = (0.7, 0.7, 0.72)

    def shoulder(c, y_face):                                           # y_face = shoulder start (thread side)
        sc = cyl_y(c, 1.4, y_face - SH["thread"], y_face).fuse(cyl_y(c, SH["d"] / 2, y_face, y_face + SH["l"]))
        return sc.fuse(cyl_y(c, SH["head_d"] / 2, y_face + SH["l"], y_face + SH["l"] + SH["head_h"]))
    yu = P.Y_UBOSS[1]
    add(f"pin_u_{tag}", side(shoulder(S["U"], yu)), "base_link", "purchased", mass_g=1.5, material="steel", color=steel)
    wash = cyl_y(S["U"], 4.5, P.Y_THIGH[1], yu + SH["l"]).cut(cyl_y(S["U"], 2.15, 0, 100))
    add(f"washer_u_{tag}", side(wash), "base_link", "purchased", mass_g=0.1, color=(0.95, 0.95, 0.9))
    FITS += [(f"pin_u_{tag}", f"link_{tag}", "D4 shoulder in a D4.1 bore"),
             (f"pin_k_{tag}", f"calf_{tag}", "D4 shoulder in a D4.1 bore"),
             (f"pin_c_{tag}", f"calf_{tag}", "D4 shoulder in a D4.1 bore")]
    if sgn > 0:
        fast(
            "U shoulder D4x8 M3 + M4 nylon washer 1.5",
            "shoulder",
            4.0,
            SH["l"],
            (S["U"][0], yu + SH["l"] + SH["head_h"], S["U"][1]),
            (0, -1, 0),
            "legs",
            ["link_l", "washer_u_l", "chassis_l"],
            thread_in="M3x4 insert in the U boss",
            engage=SH["thread"],
            depth_left=round(yu - SH["thread"] - (yu - M3_INSERT[1]), 2),
            head=(7.0, 3.0),
            tool_d=3.0,
            qty=2,
            note="link end play %.1f" % (SH["l"] - 1.5 - (P.Y_THIGH[1] - P.Y_THIGH[0])),
        )
    for key, lk_name, holder in (("K", "pin_k", f"thigh_{tag}"), ("C", "pin_c", f"link_{tag}")):
        # head outside the calf (reachable through the slot), shoulder through the calf, thread into the insert
        add(f"{lk_name}_{tag}", side(shoulder(S[key], P.Y_THIGH[1])), holder, "purchased", mass_g=1.5, material="steel",
            color=steel)
        if sgn > 0:
            fast("%s shoulder D4x8 M3" % ("knee" if key == "K" else "C"), "shoulder", 4.0, SH["l"],
                 (S[key][0], P.Y_THIGH[1] + SH["l"] + SH["head_h"], S[key][1]), (0, -1, 0), "legs",
                 ["calf_l", holder.replace("_r", "_l")], thread_in="M3x4 insert in the " + holder.split("_")[0],
                 engage=SH["thread"], depth_left=round(P.Y_THIGH[1] - SH["thread"] - (P.Y_THIGH[1] - INS4[1]), 2),
                 head=(7.0, 3.0), tool_d=3.0, qty=2,
                 note="calf end play %.1f" % (SH["l"] - (P.Y_CALF[1] - P.Y_CALF[0])))

    # wheel motor (vendor STEP): fixed part = spigot + housing with the connector window; rotor = can + face + stub
    ys, ye = P.Y_WMOTOR
    stator = cyl_y(S["W"], 10.0, P.Y_CALF[1], ys).fuse(cyl_y(S["W"], 21.0, ys, P.Y_WFIXED_END))
    add(f"h3510_stator_{tag}", side(stator), f"calf_{tag}", "purchased", mass_g=70, color=(0.35, 0.35, 0.37))
    pc = (S["W"][0] + 23.25 * W_DIR[0], S["W"][1] + 23.25 * W_DIR[1])
    plug = Part.makeBox(4.5, 7.0, 18.0, V(-2.25, 0, -9.0))                # radial 21..25.5, y 60..67, +-9 tangential
    plug.rotate(V(0, 0, 0), V(0, 1, 0), -math.degrees(W_PHI))
    plug.translate(V(pc[0], ys + 2.0, pc[1]))
    add(f"h3510_plug_{tag}", side(plug), f"calf_{tag}", "purchased", mass_g=1.0, color=(0.9, 0.9, 0.85))
    can = (
        cyl_y(S["W"], 21.0, P.Y_WFIXED_END + 0.5, ye - 3.0)
        .fuse(Part.makeCone(21.0, 18.0, 3.0, V(S["W"][0], ye - 3.0, S["W"][1]), V(0, 1, 0)))
        .fuse(cyl_y(S["W"], 3.5, ye, ye + 1.0))
    )
    add(f"h3510_rotor_{tag}", side(can), f"wheel_{tag}", "purchased", mass_g=46, color=(0.15, 0.15, 0.17))
    # hub: cup over the rotor can only (fixed housing and its connector stay free), 5.5 face plate on the rotor face,
    # 6x M3 x 8 countersunk on D16 (same screw as the rest of the csk joints), inner flange keeps the tyre
    h0, h1 = P.Y_HUB
    hub = cyl_y(S["W"], 24.5, h0, h1).cut(cyl_y(S["W"], 21.6, h0 - 1, ye))
    hub = hub.fuse(cyl_y(S["W"], 25.8, h0, h0 + 1.0).cut(cyl_y(S["W"], 21.6, h0 - 1, h0 + 2)))
    hub = hub.cut(cyl_y(S["W"], 3.8, ye - 0.5, ye + 1.6))
    hub = hub.fuse(cyl_y(S["W"], 25.0, P.Y_TYRE[1], h1).cut(cyl_y(S["W"], 21.6, P.Y_TYRE[1] - 1, h1 + 1)))   # outer lip
    for i in range(6):
        a = i * math.pi / 3
        c = (S["W"][0] + 8.0 * math.cos(a), S["W"][1] + 8.0 * math.sin(a))
        hub = hub.cut(cyl_y(c, 1.7, ye - 1, h1 + 1))
        hub = hub.cut(Part.makeCone(1.7, M3_TOP, M3_TOP - 1.7, V(c[0], h1 - (M3_TOP - 1.7), c[1]), V(0, 1, 0)))
        if sgn > 0:
            t_hi, t_lo = h1 - csk_sink(M3_TOP, M3_DK[1]), h1 - csk_sink(M3_TOP, M3_DK[0])
            fast(
                "hub to rotor M3x8 csk",
                "csk",
                3.0,
                8.0,
                (c[0], t_hi, c[1]),
                (0, -1, 0),
                "wheel module",
                ["hub_l", "h3510_rotor_l"],
                thread_in="H3510 rotor face M3, 3.5 deep",
                engage=round(ye - (t_hi - 8.0), 2),
                depth_left=round((t_lo - 8.0) - (ye - P.H3510_ROT["depth"]), 2),
                head=(M3_DK[1], M3_DK[1] / 2 - 1.5),
                tool_d=4.0,
                qty=12,
            )
    add(f"hub_{tag}", side(hub), f"wheel_{tag}", "printed", "PLA", 0.7, color=ORANGE)
    tyre = cyl_y(S["W"], P.R_WHEEL, *P.Y_TYRE).cut(cyl_y(S["W"], 24.2, P.Y_TYRE[0] - 1, P.Y_TYRE[1] + 1))
    PRESS_FITS.append((f"hub_{tag}", f"tyre_{tag}", "TPU tyre 0.3 mm interference on the hub"))
    try:
        edges = [e for e in tyre.Edges if hasattr(e.Curve, "Radius") and abs(e.Curve.Radius - P.R_WHEEL) < 0.01]
        tyre = tyre.makeFillet(4.0, edges)
    except Exception as exc:  # keep the square tyre if the fillet fails
        print("tyre fillet skipped:", exc)
    add(f"tyre_{tag}", side(tyre), f"wheel_{tag}", "printed", "TPU95A", 0.8, color=(0.3, 0.3, 0.3))
print("legs done %.1fs" % (time.time() - t0), flush=True)

# ------------------------------------------------------------------ export
doc = App.newDocument("chick")
manifest = dict(units="mm", frame="stand pose, origin hip-axis midpoint, x fwd, y left, z up",
                ground_z=-P.GROUND_DROP, parts=[], slot_polys=slot_polys,
                wing=WING, joints={})
compound = []
for p in PARTS:
    sh = p["shape"]
    ok = sh.isValid()
    bb = sh.BoundBox
    vb = sh.common(box(bb.XMin - 1, bb.XMax + 1, bb.YMin - 1, bb.YMax + 1, bb.ZMin - 1, bb.ZMax + 1)).Volume
    if abs(vb - sh.Volume) > 1e-3 * sh.Volume + 1.0:
        ok = False
        print("BOOLEAN SANITY FAILED", p["name"], sh.Volume, vb, flush=True)
    vol = sh.Volume
    if p["mass_g"] is not None:
        mass = p["mass_g"]
    else:
        mass = vol * MAT[p["material"]] * p["fill"]
    MeshPart.meshFromShape(Shape=sh, LinearDeflection=0.08, AngularDeflection=0.15).write(
        os.path.join(BUILD, "stl", p["name"] + ".stl"))
    sh.exportStep(os.path.join(BUILD, "step", p["name"] + ".step"))
    obj = doc.addObject("Part::Feature", p["name"])
    obj.Shape = sh
    compound.append(sh)
    bb = sh.BoundBox
    manifest["parts"].append(dict(
        name=p["name"], link=p["link"], kind=p["kind"], material=p["material"], fill=p["fill"],
        mass_g=round(mass, 2), volume_mm3=round(vol, 1), valid=ok, solids=len(sh.Solids),
        color=p["color"], bbox=[bb.XMin, bb.YMin, bb.ZMin, bb.XMax, bb.YMax, bb.ZMax]))
    print(f"{p['name']:20s} {p['link']:10s} {mass:7.1f} g  vol {vol:9.0f}  solids {len(sh.Solids)} valid {ok}",
          flush=True)
Part.makeCompound(compound).exportStep(os.path.join(BUILD, "cad", "chick_assembly.step"))
doc.saveAs(os.path.join(BUILD, "cad", "chick.FCStd"))

for tag, sgn in (("l", 1), ("r", -1)):
    manifest["joints"][tag] = dict(
        hip=[S["S"][0], sgn * YC, S["S"][1]], shoulder=[S["U"][0], sgn * YC, S["U"][1]],
        knee=[S["K"][0], sgn * YC, S["K"][1]], wheel=[S["W"][0], sgn * 0.5 * (P.Y_HUB[0] + P.Y_HUB[1]), S["W"][1]],
        loop_c=[S["C"][0], sgn * YC, S["C"][1]])
lim = {}
for name, z in (("crouch", P.Z_CROUCH), ("stand", P.Z_STAND), ("extended", P.Z_EXT)):
    lim[name] = P.joint_angles(P.leg_pose(z))
manifest["poses"] = lim
manifest["fasteners"] = FASTENERS
manifest["imu"] = dict(part="imu_dm_l1", pos=[IMU_C[0], IMU_C[1], 0.5 * (IMU_Z[0] + IMU_Z[1])],
                       note="housing centre; DM-IMU-L1 top face down: its Z = robot -z, X / Y along robot x / y "
                            "(signs by the housing marking), set as the mounting direction in the vendor tool")
manifest["press_fits"] = PRESS_FITS
manifest["fits"] = FITS
for fs in FASTENERS:
    print(
        "FASTENER %-40s engage %-5s left %-5s %s" % (fs["name"], fs["engage"], fs["depth_left"], fs["note"]), flush=True
    )
total = sum(p["mass_g"] for p in manifest["parts"])
manifest["total_mass_g"] = round(total, 1)
json.dump(manifest, open(os.path.join(BUILD, "manifest.json"), "w"), indent=1)
print("TOTAL %.1f g, %d parts, %.1fs" % (total, len(PARTS), time.time() - t0), flush=True)
