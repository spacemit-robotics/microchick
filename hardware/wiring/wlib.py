"""Read-only helpers for the wiring study: STL loading, leg placement per pose, slicing."""
import json
import math
import os
import xml.etree.ElementTree as ET
import numpy as np
from microchick import geometry as P
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

S0 = P.STAND
MAN = json.load(open(os.path.join(ROOT, "hardware", "reference", "manifest.json")))
LINK = {p["name"]: p["link"] for p in MAN["parts"]}


def load_stl(name):
    raw = open(os.path.join(ROOT, "resources", "meshes", name + ".stl"), "rb").read()
    if raw[:5] == b"solid" and b"facet" in raw[:300]:
        v = [
            list(map(float, line.split()[1:4]))
            for line in raw.decode().splitlines()
            if line.strip().startswith("vertex")
        ]
        return np.array(v).reshape(-1, 3, 3)
    n = np.frombuffer(raw[80:84], "<u4")[0]
    rec = np.frombuffer(raw[84:84 + 50 * n], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    return rec["v"].astype(float)


def outline(name):
    return {"cover_front": "#BC6400", "cover_rear": "#1968A3"}.get(name, "#353C46")


def assembly_meshes():
    """Return (part name, link, triangle array) in the hip frame, in mm.

    The skeleton STLs are stored in the standing pose. Only the printed
    cover parts need their local print coordinates rotated and translated.
    Select the visible parts from the published model, excluding reference parts.
    """
    from scipy.spatial.transform import Rotation

    model = ET.parse(os.path.join(ROOT, "resources", "mjcf", "chick.xml"))
    for geom in model.iter("geom"):
        name = geom.get("name", "")
        if not name.startswith("v_") or not geom.get("mesh"):
            continue
        name = name[2:]
        triangles = load_stl(geom.get("mesh"))
        if name.startswith("cover_"):
            quat = np.fromstring(geom.get("quat"), sep=" ")
            rot = Rotation.from_quat(np.roll(quat, -1)).as_matrix()
            pos = np.fromstring(geom.get("pos"), sep=" ") * 1000
            yield name, "base_link", triangles @ rot.T + pos
        else:
            yield name, LINK[name], triangles


def poses(step=2.0):
    zs = list(np.arange(P.Z_CROUCH, P.Z_EXT - 1e-6, -step)) + [P.Z_EXT]
    return [P.leg_pose(z) for z in zs]


def xform(link, pose):
    """4x4 matrix taking stand-pose coordinates of a part on `link` to `pose` (left side)."""
    q = P.joint_angles(pose)
    def rot(c, a):
        ca, sa = math.cos(a), math.sin(a)
        return np.array([[ca, 0, sa, c[0] - ca * c[0] - sa * c[1]], [0, 1, 0, 0],
                         [-sa, 0, ca, c[1] + sa * c[0] - ca * c[1]], [0, 0, 0, 1]])
    if link.startswith("thigh"):
        return rot(S0["S"], q["hip"])
    if link.startswith("link"):
        return rot(S0["U"], q["shoulder"])
    if link.startswith("calf") or link.startswith("wheel"):
        m = rot(S0["K"], q["calf_abs"])
        t = np.eye(4)
        t[0, 3] = pose["K"][0] - S0["K"][0]
        t[2, 3] = pose["K"][1] - S0["K"][1]
        return t @ m
    return np.eye(4)


def apply(m, pts):
    pts = np.asarray(pts, float)
    return pts @ m[:3, :3].T + m[:3, 3]


def slice_y(tris, y0):
    """Segments (N, 2, 2) in x-z where the plane y = y0 cuts the triangles."""
    y = tris[:, :, 1] - y0
    s = np.sign(y)
    keep = (s.max(1) > 0) & (s.min(1) < 0)
    t, y = tris[keep], y[keep]
    out = []
    for i, j in ((0, 1), (1, 2), (2, 0)):
        a, b = t[:, i], t[:, j]
        ya, yb = y[:, i], y[:, j]
        cross = (ya > 0) != (yb > 0)
        f = np.where(cross, ya / np.where(cross, ya - yb, 1), 0)
        p = a + (b - a) * f[:, None]
        out.append((cross, p[:, [0, 2]]))
    segs = []
    for k in range(len(t)):
        pts = [p[k] for c, p in out if c[k]]
        if len(pts) == 2:
            segs.append(pts)
    return np.array(segs) if segs else np.zeros((0, 2, 2))
