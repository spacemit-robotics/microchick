"""Tolerance coupons: every hole / fit of the robot at its modelled size, printed before the real parts.
Run: freecadcmd -c "exec(open('hardware/cad/coupon.py').read())" -> build/stl/coupon_holes.stl, coupon_rings.stl"""
import os
import math
import json
import sys
import FreeCAD as App
import Part
import MeshPart
# FreeCAD executes this file without adding the CAD directory to sys.path.
sys.path.insert(0, os.path.join(os.environ.get("CHICK_ROOT", os.getcwd()), "hardware", "cad"))
import params as P

ROOT = os.environ.get("CHICK_ROOT", os.getcwd())
V = App.Vector
R3 = P.CSK["M3"]["top"] / 2


def zc(x, y, r, z0, z1):
    return Part.makeCylinder(r, z1 - z0, V(x, y, z0), V(0, 0, 1))


T = 7.0
plate = Part.makeBox(98, 34, T)
plate = plate.cut(
    Part.makeBox(4, 4, T + 2, V(-2, -2, -1)).rotated(V(0, 0, 0), V(0, 0, 1), 45)
)  # corner mark = feature 1
F = []                     # (no, label, x, y, cut solid)
row1 = [
    (
        "1",
        "D4.1 through - pivot bore; ream with a 4.1 drill, D4 shoulder must turn freely",
        lambda x, y: zc(x, y, 2.05, -1, T + 1),
    ),
    (
        "2",
        "D4.1 x 6.7 - M3x4 insert pressed flush in a deep hole (keel / mast / U boss)",
        lambda x, y: zc(x, y, 2.05, T - 6.7, T + 1),
    ),
    ("3", "D4.1 x 5.0 - M3x4 insert (thigh / link / wing bosses)", lambda x, y: zc(x, y, 2.05, T - 5.0, T + 1)),
    ("4", "D2.9 through - M2.5 clearance (IMU screws through the shelf)", lambda x, y: zc(x, y, 1.45, -1, T + 1)),
    ("5", "D3.4 through - M3 clearance", lambda x, y: zc(x, y, 1.7, -1, T + 1)),
    (
        "6",
        "M3 countersink (D%.1f top) + D3.4 - every countersunk screw" % (2 * R3),
        lambda x, y: zc(x, y, 1.7, -1, T + 1).fuse(
            Part.makeCone(1.7, R3, R3 - 1.7, V(x, y, T - (R3 - 1.7)), V(0, 0, 1))
        ),
    ),
]
row2 = [
    ("7", "D6.2 x 3.2 - 6x3 magnet pocket", lambda x, y: zc(x, y, 3.1, T - 3.2, T + 1)),
    ("8", "D2.2 x 6 - M2.5 pan pilot (K1 standoffs)", lambda x, y: zc(x, y, 1.1, T - 6, T + 1)),
    ("9", "M3 hex nut trap AF 5.8 x 2.6 + D3.4", None),
    (
        "10",
        "D6.2 x 3.2 counterbore + D3.4 - M3 socket head",
        lambda x, y: zc(x, y, 1.7, -1, T + 1).fuse(zc(x, y, 3.1, T - 3.2, T + 1)),
    ),
    ("11", "D8.2 through - power button", lambda x, y: zc(x, y, 4.1, -1, T + 1)),
]
for i, (no, lab, fn) in enumerate(row1):
    x, y = 8 + i * 13.5, 9
    plate = plate.cut(fn(x, y))
    F.append((no, lab, x, y))
for i, (no, lab, fn) in enumerate(row2):
    x, y = 8 + i * 16.0, 25
    if fn is None:
        rc = (2.75 + 0.15) / math.cos(math.pi / 6)
        hx = Part.Face(Part.makePolygon([V(x + rc * math.cos(a), y + rc * math.sin(a), T - 2.6)
                                         for a in [k * math.pi / 3 for k in range(7)]])).extrude(V(0, 0, 3))
        cut = hx.fuse(zc(x, y, 1.7, -1, T + 1))
    else:
        cut = fn(x, y)
    plate = plate.cut(cut)
    F.append((no, lab, x, y))

rings = []
specs = [("A", "J3507 sleeve bore D46.4 (motor D46 slides in, no play)", 23.2, 26.0, 6.0),
         ("B", "hub cup D43.2 over the H3510 rotor can D42 (must clear)", 21.6, 24.5, 6.0),
         ("C", "calf spigot pocket D20.2 x 1.6 for the H3510 D20 spigot", 10.1, 14.0, 3.0)]
x = 0.0
for k, (no, lab, ri, ro, h) in enumerate(specs):
    x += ro
    if no == "C":
        r = zc(x, 0, ro, 0, h).cut(zc(x, 0, ri, h - 1.6, h + 1)).cut(zc(x, 0, 2.0, -1, h + 1))
    else:
        r = zc(x, 0, ro, 0, h).cut(zc(x, 0, ri, -1, h + 1))
    rings.append(r)
    F.append((no, lab, round(x, 1), 0.0))
    x += ro + 4
ring_shape = rings[0].fuse(rings[1:]) if len(rings) > 1 else rings[0]
os.makedirs(os.path.join(ROOT, "build/stl"), exist_ok=True)
for name, sh in (("coupon_holes", plate), ("coupon_rings", ring_shape)):
    assert sh.isValid()
    MeshPart.meshFromShape(Shape=sh, LinearDeflection=0.03, AngularDeflection=0.1).write(
        os.path.join(ROOT, "build/stl", name + ".stl")
    )
json.dump(
    [dict(no=a, what=b, x=c, y=d) for a, b, c, d in F], open(os.path.join(ROOT, "build/coupon_map.json"), "w"), indent=1
)
print("coupons ok", plate.Volume, ring_shape.Volume)
