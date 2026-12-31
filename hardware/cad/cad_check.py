"""FreeCAD interference + kinematic sweep check (run with freecadcmd)."""
import json
import math
import os
import sys
import itertools
import FreeCAD as App
import Part
# FreeCAD executes this file without adding the CAD directory to sys.path.
sys.path.insert(0, os.path.join(os.environ.get("CHICK_ROOT", os.getcwd()), "hardware", "cad"))
import params as P

ROOT = os.environ.get("CHICK_ROOT", os.getcwd())
V = App.Vector
man = json.load(open(os.path.join(ROOT, "build/manifest.json")))
shapes = {p["name"]: Part.read(os.path.join(ROOT, "build/step", p["name"] + ".step")) for p in man["parts"]}
link = {p["name"]: p["link"] for p in man["parts"]}
report = dict(static=[], sweep=[], clearance={}, checks={})

def overlap(a, b):
    if not a.BoundBox.intersect(b.BoundBox):
        return 0.0
    v = a.common(b).Volume
    return min(v, a.Volume, b.Volume)

# 1) static, stand pose, every pair
names = list(shapes)
worst = []
for a, b in itertools.combinations(names, 2):
    v = overlap(shapes[a], shapes[b])
    if v > 0.5:
        worst.append((a, b, round(v, 1)))
press = {tuple(sorted(p[:2])) for p in man.get("press_fits", [])}
report["press_fits"] = [w for w in worst if tuple(sorted(w[:2])) in press]
worst = [w for w in worst if tuple(sorted(w[:2])) not in press]
report["static"] = worst
print("PRESS FITS (intended):", report["press_fits"], flush=True)
print("STATIC overlaps > 0.5 mm3:", worst if worst else "none", flush=True)

# 2) sweep crouch -> extended, left leg (right is a mirror)
S0 = P.STAND
def placement_for(part, pose):
    q = P.joint_angles(pose)
    lk = link[part]
    def rot_about(c, ang):  # rotation about +y through (c_x, c_z): angle ang -> ang - q
        # FreeCAD rotation about +y by +a maps x->x cos a - z sin a ... use explicit matrix
        ca, sa = math.cos(ang), math.sin(ang)
        mm = App.Matrix(
            ca, 0, sa, c[0] - ca * c[0] - sa * c[1], 0, 1, 0, 0, -sa, 0, ca, c[1] + sa * c[0] - ca * c[1], 0, 0, 0, 1
        )
        return mm
    if lk.startswith("thigh"):
        return rot_about(S0["S"], q["hip"])
    if lk.startswith("link"):
        return rot_about(S0["U"], q["shoulder"])
    if lk.startswith("calf") or lk.startswith("wheel"):
        mm = rot_about(S0["K"], q["calf_abs"])
        Kn = pose["K"]
        t = App.Matrix()
        t.move(V(Kn[0] - S0["K"][0], 0, Kn[1] - S0["K"][1]))
        return t.multiply(mm)
    return None

# sanity of the transform: moved stand points must land on the pose points
def chk(pose):
    errs = []
    for part, pt_stand, pt_pose in (("thigh_l", S0["K"], pose["K"]), ("link_l", S0["C"], pose["C"]),
                                    ("calf_l", S0["C"], pose["C"]), ("calf_l", S0["W"], pose["W"])):
        m = placement_for(part, pose)
        v = m.multVec(V(pt_stand[0], 0, pt_stand[1]))
        errs.append(math.hypot(v.x - pt_pose[0], v.z - pt_pose[1]))
    return max(errs)

leg = [n for n in names if link[n] in ("thigh_l", "link_l", "calf_l", "wheel_l")]
body = [n for n in names if link[n] == "base_link"]
zs = [P.Z_CROUCH - 0.0 - 3.0 * i for i in range(int((P.Z_CROUCH - P.Z_EXT) / 3.0) + 1)] + [P.Z_EXT]
maxerr = 0.0
mind = {}
hits = []
for z in zs:
    pose = P.leg_pose(z)
    maxerr = max(maxerr, chk(pose))
    moved = {}
    for n in leg:
        sh = shapes[n].copy()
        sh = sh.transformGeometry(placement_for(n, pose)) if False else sh
        sh.transformShape(placement_for(n, pose))
        moved[n] = sh
    pairs = [(a, b) for a in leg for b in body] + [
        (a, b) for a, b in itertools.combinations(leg, 2) if link[a] != link[b]
    ]
    for a, b in pairs:
        sa = moved[a]
        sb = moved[b] if b in moved else shapes[b]
        v = overlap(sa, sb)
        if v > 0.5:
            hits.append((z, a, b, round(v, 1)))
    for a, b in (
        ("tyre_l", "shell_lower"),
        ("tyre_l", "wing_l"),
        ("h3510_rotor_l", "shell_lower"),
        ("calf_l", "shell_lower"),
        ("calf_l", "wing_l"),
        ("thigh_l", "link_l"),
        ("thigh_l", "shell_lower"),
        ("link_l", "shell_upper"),
        ("link_l", "shell_lower"),
        ("calf_l", "shell_upper"),
        ("link_l", "battery_6s850"),
        ("thigh_l", "pin_u_l"),
        ("h3510_stator_l", "wing_l"),
    ):
        sb = moved[b] if b in moved else shapes[b]
        d = moved[a].distToShape(sb)[0]
        if (a, b) not in mind or d < mind[(a, b)][0]:
            mind[(a, b)] = (round(d, 2), z)
report["sweep"] = hits
report["clearance"] = {f"{a}|{b}": v for (a, b), v in mind.items()}
report["checks"]["transform_err_mm"] = maxerr
print("SWEEP poses:", len(zs), "transform err %.4f mm" % maxerr)
print("SWEEP overlaps > 0.5 mm3:", hits if hits else "none")
for k, v in sorted(mind.items(), key=lambda kv: kv[1][0]):
    print("  min clearance %-32s %6.2f mm at axle z %.0f" % ("|".join(k), v[0], v[1]))

# 3) ground and stance
bb_all = Part.makeCompound([shapes[n] for n in body]).optimalBoundingBox()
tyre = shapes["tyre_l"].optimalBoundingBox()
report["checks"]["tyre_bottom_z"] = tyre.ZMin
report["checks"]["body_bottom_z"] = bb_all.ZMin
report["checks"]["ground_z"] = man["ground_z"]
print("ground z %.1f, tyre bottom %.2f, lowest body part %.1f (clearance %.1f mm)" % (
    man["ground_z"], tyre.ZMin, bb_all.ZMin, bb_all.ZMin - man["ground_z"]))
json.dump(report, open(os.path.join(ROOT, "build/cad_check.json"), "w"), indent=1)
