"""Every screw as a solid (head + shank) against every part (FreeCAD, exact booleans):
  - printed parts the screw passes through must have their hole there (overlap ~ 0)
  - no other part may be hit
  - a straight tool (hex key / screwdriver) from the head outwards, against the parts already in place
  - thread engagement and depth left, from the build
  - seat: share of a 0.3 mm layer under the head's bearing face that is material (countersink cone / flat annulus)
  - magnets: pocket wall round the side and behind one face, the other face open in the pocket's own part
    (the way in), and the air gap of each head / post pair
Run: freecadcmd -c "exec(open('hardware/cad/fastener_check.py').read())" """
import json
import math
import os
import sys
import FreeCAD as App
import Part
# FreeCAD executes this file without adding the CAD directory to sys.path.
sys.path.insert(0, os.path.join(os.environ.get("CHICK_ROOT", os.getcwd()), "hardware", "cad"))
import assembly_order as AO

ROOT = os.environ.get("CHICK_ROOT", os.getcwd())
V = App.Vector
man = json.load(open(os.path.join(ROOT, "build/manifest.json")))
kind = {p["name"]: p["kind"] for p in man["parts"]}
shapes = {n: Part.read(os.path.join(ROOT, "build/step", n + ".step")) for n in kind}
names = list(shapes)
print("unplaced parts (not in assembly_order):", AO.unplaced(names), flush=True)


def cyl(r, a, b):
    d = b - a
    return Part.makeCylinder(r, d.Length, a, d)


def screw_solid(f):
    T, A = V(*f["top"]), V(*f["axis"])
    hd, hh = f["head"]
    r = f["d"] / 2
    if f["kind"] == "csk":                          # 90 deg cone; DIN 7991 small sizes add a straight rim on top
        rim = hh - (hd - f["d"]) / 2
        head = Part.makeCone(hd / 2, r, hh - max(rim, 0.0), T + A * max(rim, 0.0), A)
        if rim > 0.01:
            head = head.fuse(cyl(hd / 2, T, T + A * rim))
        shank = cyl(r, T + A * hh, T + A * f["L"])
    else:
        head = cyl(hd / 2, T, T + A * hh)
        shank = cyl(r, T + A * hh, T + A * (hh + f["L"]))
    return head.fuse(shank)


SEAT_MIN = dict(csk=0.75, socket=0.6, pan=0.6)


def seat_share(f):
    """Share of a 0.3 mm layer under the bearing face of the head that lies in the parts it clamps."""
    T, A = V(*f["top"]), V(*f["axis"])
    hd, hh = f["head"]
    r = f["d"] / 2
    if f["kind"] == "csk":
        rim = max(hh - (hd - f["d"]) / 2, 0.0)
        c0 = Part.makeCone(hd / 2, r, hh - rim, T + A * rim, A)
        lay = Part.makeCone(hd / 2, r, hh - rim, T + A * (rim + 0.3), A).cut(c0)
    else:
        lay = cyl(hd / 2, T + A * hh, T + A * (hh + 0.3))
    lay = lay.cut(cyl(r * 1.15, T - A, T + A * (hh + 2.0)))
    got = sum(overlap(lay, shapes[n]) for n in f["through"] if n in shapes)
    return got / lay.Volume


def overlap(a, b):
    if not a.BoundBox.intersect(b.BoundBox):
        return 0.0
    return a.common(b).Volume


rows, bad = [], []
for f in man["fasteners"]:
    hits, holes = [], []
    if f["kind"] != "shoulder":                     # shoulder screws are parts already (pin_*), cad_check covers them
        sol = screw_solid(f)
        for n in names:
            v = overlap(sol, shapes[n])
            if v < 0.05:
                continue
            if n in f["through"]:
                if kind[n] == "printed" and v > 0.5 and n != f.get("host"):
                    holes.append("%s %.1f" % (n, v))      # printed part on the path without a hole
            else:
                hits.append("%s %.1f" % (n, v))
    # tool: straight, from the head top outwards, in 5 mm pieces up to 60 mm
    T, A = V(*f["top"]), V(*f["axis"])
    present = [n for n in AO.installed_by(names, f["step"])]
    free = 60.0
    blocker = ""
    for k in range(12):
        seg = cyl(f["tool_d"] / 2, T - A * (0.3 + 5 * k), T - A * (5 * (k + 1)))
        hit = [n for n in present if overlap(seg, shapes[n]) > 0.05]
        if hit:
            free, blocker = 5.0 * k, ",".join(hit)
            break
    seat = round(seat_share(f), 2) if f["kind"] in SEAT_MIN else None
    ok = (
        not hits
        and not holes
        and free >= 40.0
        and (seat is None or seat >= SEAT_MIN[f["kind"]])
        and (f["engage"] is None or f["engage"] >= 0.8 * f["d"] - 1e-6)
        and (f["depth_left"] is None or f["depth_left"] >= 0.3)
    )
    row = dict(
        name=f["name"],
        qty=f["qty"],
        at=[round(v, 1) for v in f["top"]],
        step=f["step"],
        engage=f["engage"],
        depth_left=f["depth_left"],
        seat=seat,
        tool_free_mm=free,
        blocker=blocker,
        hits=hits,
        missing_holes=holes,
        note=f["note"],
        ok=ok,
    )
    rows.append(row)
    if not ok:
        bad.append(row)
    print("%-4s %-42s %-18s eng %-5s left %-5s seat %-4s tool %4.0f %s %s %s" % (
        "OK" if ok else "BAD", f["name"], str(row["at"]), f["engage"], f["depth_left"], seat, free, blocker,
        ("HITS " + "; ".join(hits)) if hits else "", ("NO HOLE " + "; ".join(holes)) if holes else ""), flush=True)
# magnets: side wall and the wall behind one face (0.15 .. 1.0 mm out) and the other face open in the host part
# (the printed part holding most of the side wall); pairs: coaxial, 0.2 .. 1.0 mm air
printed = [n for n in names if kind[n] == "printed"]
mags = sorted(n for n in names if n.startswith("magnet"))
mrows = []
for n in mags:
    sh = shapes[n]
    faces = [f for f in sh.Faces if f.Surface.TypeId == "Part::GeomPlane"]
    c = [f.CenterOfMass for f in faces]
    ax = c[1] - c[0]
    h = ax.Length
    ax.normalize()
    rad = math.sqrt(faces[0].Area / math.pi)
    side = cyl(rad + 1.0, c[0], c[1]).cut(cyl(rad + 0.15, c[0] - ax, c[1] + ax))
    cover = {p: overlap(side, shapes[p]) / side.Volume for p in printed}
    host = max(cover, key=cover.get)
    end_s = [cyl(rad, c[0] - ax * 1.0, c[0] - ax * 0.15), cyl(rad, c[1] + ax * 0.15, c[1] + ax * 1.0)]
    ends = [overlap(e, shapes[host]) / e.Volume for e in end_s]
    r = dict(name=n, host=host, side=round(sum(cover.values()), 2), ends=[round(e, 2) for e in ends])
    gap = None
    if n.startswith("magnet_head_"):
        o = shapes[n.replace("head", "post")]
        oc = o.BoundBox.Center
        gap = round(sh.BoundBox.ZMin - o.BoundBox.ZMax, 2)
        r["gap"], r["offset"] = gap, round(math.hypot(oc.x - sh.BoundBox.Center.x, oc.y - sh.BoundBox.Center.y), 2)
    r["ok"] = (
        r["side"] >= 0.9
        and max(ends) >= 0.9
        and min(ends) <= 0.1
        and (gap is None or (0.2 <= gap <= 1.0 and r["offset"] < 0.1))
    )
    mrows.append(r)
    print(
        "%-4s %-16s in %-12s side %.2f  ends %s (one walled, one open)  %s"
        % (
            "OK" if r["ok"] else "BAD",
            n,
            host,
            r["side"],
            r["ends"],
            "gap %.2f offset %.2f" % (gap, r["offset"]) if gap is not None else "",
        ),
        flush=True,
    )
mbad = [r for r in mrows if not r["ok"]]
if not mags:
    mbad.append(dict(name="no magnets found"))
json.dump(dict(rows=rows, bad=len(bad), magnets=mrows, magnets_bad=len(mbad)),
          open(os.path.join(ROOT, "build/fastener_check.json"), "w"), indent=1)
print(
    "FASTENER CHECK: %d entries, %d bad; magnets %d, %d bad" % (len(rows), len(bad), len(mrows), len(mbad)), flush=True
)
