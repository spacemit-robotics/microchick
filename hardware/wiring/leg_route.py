"""Wheel harnesses in the front/rear shell. Distances are in millimetres.

Follow the calf, wrap the knee, leave slack at the hip, then route past the
battery to the inner adapter. Sample the nominal harness against the installed
meshes. The flexible curves are geometric envelopes, not a wire stiffness model.
"""

import json
import math
import os
from pathlib import Path

import numpy as np

if __package__:
    from .wlib import S0, P, apply, xform, poses, assembly_meshes
    from .geom import Mesh
else:
    from wlib import S0, P, apply, xform, poses, assembly_meshes
    from geom import Mesh

OUT = Path(__file__).resolve().parent / "out"
R = float(os.environ.get("CABLE_R", 1.6))  # 8 x SH1.0 wires bunched ~ D3.2
GAP = 0.2
S, K, W, C, U = (np.array(S0[k]) for k in ("S", "K", "W", "C", "U"))
u = (K - W) / np.linalg.norm(K - W)  # W -> K along the calf
n = np.array([-u[1], u[0]])
n = n if n[0] < 0 else -n  # lower-back side of the K-W plate


def P3(xz, y):
    return np.array([xz[0], y, xz[1]])


def polar(c, r, deg):
    return c + r * np.array([math.cos(math.radians(deg)), math.sin(math.radians(deg))])


ang_back = math.degrees(math.atan2(*(K - S)[::-1]))  # beyond the thigh tip, stand pose
Y_OUT = P.Y_CALF[1] + R + GAP  # on the calf outer face
Y_CALF = 0.5 * (P.Y_CALF[0] + P.Y_CALF[1])  # beside the calf edge, mid layer
Y_TH = P.Y_THIGH[0] - R - GAP  # under the thigh (channel)
Y_RETURN = 37.8  # nominal return leg of the hip loop, inboard of the moving thigh
def hw(d):
    return 10.0 - 2.0 * d / np.linalg.norm(K - W)  # calf plate half-width at d from W
L = np.linalg.norm(K - W)
calf_nodes = [
    P3(W + 27.2 * u, 63.5),
    P3(W + 31 * u, Y_OUT),
    P3(W + 35 * u + (hw(35) + R + GAP) * n, Y_OUT),
    P3(W + 39 * u + (hw(39) + R + GAP) * n, Y_CALF),
]
for d in np.linspace(50, L - 10, 6):
    calf_nodes.append(P3(W + d * u + (hw(d) + R + GAP) * n, Y_CALF))
Y_KB, A_K, Y_TIP, A_CALF, R_WRAP = 52.0, 8.0, 45.0, 195.0, 10.5
e = K - A_K * u + (hw(L - A_K) + R + GAP) * n
calf_nodes.append(P3(e, Y_KB))
calf_nodes.append(P3(K + R_WRAP * n, Y_KB))  # end of the straight edge = start of the K disc rim
a0 = math.degrees(math.atan2(n[1], n[0])) % 360
for a in np.linspace(a0, A_CALF, 6)[1:]:
    calf_nodes.append(P3(polar(K, R_WRAP, a), Y_KB))
r_tip = R_WRAP
thigh_nodes = [
    P3(polar(K, r_tip, ang_back), Y_TIP),
    P3(polar(K, r_tip, ang_back), Y_TH),
    P3(polar(K, 3.0, ang_back), Y_TH),
    P3(K, Y_TH),
]
R_T2 = float(os.environ.get("R_T2", 32.0))
for r in np.linspace(np.linalg.norm(K - S) - 10, R_T2, 4):
    thigh_nodes.append(P3(S + r * (K - S) / np.linalg.norm(K - S), Y_TH))
F1 = P3(polar(S, 40.0, 192.0), Y_RETURN)
# Both sample harnesses use the inner socket. The left cable crosses over
# the adapters to the front, while the right cable ends at the rear.
along_battery = [F1, (-50, 31, 12), (-50, 29.5, 22)]
body_nodes = np.array(along_battery + [
    (-47, 27, 34), (-40, 25, 51), (-30, 23, 57), (-14, 19, 57),
    (9, 13, 57), (20, 9, 54), (22, 7, 50), (20, 6, 43), (9, 6, 42.5),
])
right_body = np.array(along_battery + [
    (-48, 27, 31), (-44, 18, 34), (-35, 10, 40), (-24, 11, 42.5),
]) * [1, -1, 1]
SECTIONS = [
    ("calf", "calf_l", calf_nodes),
    ("knee span", None, (calf_nodes[-1], "calf_l", thigh_nodes[0], "thigh_l")),
    ("thigh", "thigh_l", thigh_nodes),
    ("hip loop", None, (thigh_nodes[-1], "thigh_l", F1, "base_link")),
    ("to adapter", "base_link", body_nodes),
]


def polyline_len(nodes):
    return sum(np.linalg.norm(nodes[i + 1] - nodes[i]) for i in range(len(nodes) - 1))


def sample(nodes, step=0.5):
    out = []
    for i in range(len(nodes) - 1):
        a, b = nodes[i], nodes[i + 1]
        k = max(1, int(math.ceil(np.linalg.norm(b - a) / step)))
        out += [a + (b - a) * j / k for j in range(k)]
    out.append(nodes[-1])
    return np.array(out)


HIP_LOOP = 23.0
AXIS = {
    "knee span": lambda p: np.array([p["K"][0], 0.0, p["K"][1]]),
    "hip loop": lambda p: np.array([0.0, 0.0, 0.0]),
}


def helix(a, b, axis, k=24):
    """Cable wrapped round the joint axis from a to b the short way: radius, angle and y linear."""
    va, vb = a[[0, 2]] - axis[[0, 2]], b[[0, 2]] - axis[[0, 2]]
    ra, rb = np.linalg.norm(va), np.linalg.norm(vb)
    ta, tb = math.atan2(va[1], va[0]), math.atan2(vb[1], vb[0])
    dt = (tb - ta + math.pi) % (2 * math.pi) - math.pi
    out = []
    for i in range(k):
        f = i / (k - 1)
        r, t = ra + (rb - ra) * f, ta + dt * f
        out.append(np.array([axis[0] + r * math.cos(t), a[1] + (b[1] - a[1]) * f, axis[2] + r * math.sin(t)]))
    return out


def arc(a, b, length, axis, k=28):
    """Cable of 3D `length` between a and b: circular arc in x-z bulging away from the joint axis, y linear."""
    a2, b2, ax2 = a[[0, 2]], b[[0, 2]], axis[[0, 2]]
    c = np.linalg.norm(b2 - a2)
    dy = b[1] - a[1]
    A = math.sqrt(max(length**2 - dy**2, 0.0))
    if A <= c + 1e-6 or c < 1e-6:
        return [a, b]
    lo, hi = 1e-6, math.pi - 1e-6
    for _ in range(60):
        th = 0.5 * (lo + hi)
        if c * th / math.sin(th) < A:
            lo = th
        else:
            hi = th
    rad = c / (2 * math.sin(th))
    h = rad * (1 - math.cos(th))
    m = 0.5 * (a2 + b2)
    d = (b2 - a2) / c
    perp = np.array([-d[1], d[0]])
    if perp @ (m - ax2) < 0:
        perp = -perp
    ctr = m - perp * (rad - h)
    out = []
    for i, t in enumerate(np.linspace(-th, th, k)):
        q = ctr + rad * (math.cos(t) * perp + math.sin(t) * d)
        out.append(np.array([q[0], a[1] + dy * i / (k - 1), q[1]]))
    out[0], out[-1] = a, b
    return out


def route(p):
    for title, carrier, nodes in SECTIONS:
        if carrier is not None:
            yield title, apply(xform(carrier, p), np.array(nodes))
            continue
        a, la, b, lb = nodes
        pa, pb = apply(xform(la, p), a[None])[0], apply(xform(lb, p), b[None])[0]
        if title == "knee span":
            yield title, helix(pa, pb, AXIS[title](p))
        else:
            yield title, arc(pa, pb, HIP_LOOP, AXIS[title](p))


def side_route(pose, side):
    """Wheel cable paths including the right board's socket offset."""
    for title, nodes in route(pose):
        if side == "right":
            nodes = right_body if title == "to adapter" else np.array(nodes) * [1, -1, 1]
        yield title, nodes


def measure(side):
    meshes = [(n, link, Mesh(tr)) for n, link, tr in assembly_meshes()]
    results = {}
    lengths = {}
    sampled = {round(float(p["W"][1]), 6): p for p in poses(1.0)}
    for index, (z, p) in enumerate(sampled.items()):
        inverses = {link: np.linalg.inv(xform(link, p)) for link in {link for _, link, _ in meshes}}
        for title, nodes in side_route(p, side):
            lengths.setdefault(title, []).append(polyline_len(nodes))
            pts = sample(nodes)
            for name, link, surface in meshes:
                if title == "to adapter" and link == "base_link" and index > 0:
                    continue
                local = apply(inverses[link], pts)
                dist = surface.dist(local, reach=R + 4.1) - R
                i = int(np.argmin(dist))
                key = (title, name)
                if dist[i] < 4.0 and (key not in results or dist[i] < results[key][0]):
                    results[key] = (float(dist[i]), float(z), np.round(pts[i], 1).tolist())
    return dict(
        cable_d=2 * R,
        units="mm",
        side=side,
        poses=len(sampled),
        lengths={k: [round(min(v), 1), round(max(v), 1)] for k, v in lengths.items()},
        clearance=[
            dict(section=k[0], part=k[1], clear=round(v[0], 2), at_axle_z=v[1], point=v[2])
            for k, v in sorted(results.items(), key=lambda row: row[1][0])
        ],
    )


if __name__ == "__main__":
    reports = [measure(side) for side in ("left", "right")]
    OUT.mkdir(exist_ok=True)
    (OUT / "leg_route.json").write_text(json.dumps(reports, indent=2) + "\n")
    lines = ["Model samples only. Allow extra length for connectors, slack and strain relief."]
    for report in reports:
        lines += [
            "",
            f"{report['side']} leg, {report['poses']} axle heights, cable diameter {2 * R:g} mm",
            "Path length range (mm)",
        ]
        for title, (lo, hi) in report["lengths"].items():
            lines.append(f"{title:14s} {lo:.1f} to {hi:.1f}")
        lines.append("Minimum sampled gaps below 4 mm (negative values indicate interference)")
        for item in report["clearance"]:
            lines.append(
                "{section:14s} {part:20s} {clear:6.2f} mm at axle z = {at_axle_z:.0f}".format(**item)
            )
    (OUT / "leg_route.txt").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))
