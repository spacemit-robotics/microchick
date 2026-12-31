"""Zip-tie / tape wraps round the calf and thigh: strap points vs every other part over the stroke. Read-only."""
import numpy as np
from wlib import P, S0, apply, assembly_meshes, poses, xform
from geom import Mesh
S, K, W, C = (np.array(S0[k]) for k in ("S", "K", "W", "C"))
meshes = {n: (link, Mesh(tr)) for n, link, tr in assembly_meshes()}
T = 0.7                                                   # strap / tape build-up
def ring(c, d, hw, y0, y1, k=10):
    """Points of a strap wrapped round a plate at centre-line point c, plate direction d, half-width hw, y0..y1."""
    nrm = np.array([-d[1], d[0]])
    pts = []
    for s in np.linspace(-hw, hw, k):
        q = c + s * nrm
        pts += [[q[0], y0 - T, q[1]], [q[0], y1 + T, q[1]]]
    for sg in (1, -1):
        q = c + sg * (hw + T) * nrm
        pts += [[q[0], y, q[1]] for y in np.linspace(y0, y1, 5)]
    return np.array(pts)
u = (K - W) / np.linalg.norm(K - W)
L = np.linalg.norm(K - W)
dT = (K - S) / np.linalg.norm(K - S)
LT = np.linalg.norm(K - S)
cands = []
for dk in (20, 25, 30, 35, 45, 60, 80, 95):               # calf, distance from K towards W
    d = L - dk
    cands.append(("calf %2d mm below K" % dk, "calf_l", ring(W + d * u, u, 10.0 - 2.0 * d / L, *P.Y_CALF)))
for r in (30, 34, 38, 42, 48, 55, 62):                     # thigh, distance from the hip axis
    hw = 15.5 - (15.5 - 7.0) * r / LT
    cands.append(("thigh r %2d from hip" % r, "thigh_l", ring(S + r * dT, dT, hw, *P.Y_THIGH)))
PS = poses(1.0)
for title, lk, pts in cands:
    worst = (99, None, None)
    for p in PS:
        w = apply(xform(lk, p), pts)
        for n, (link, me) in meshes.items():
            if link == lk or (lk == "calf_l" and link == "wheel_l"):
                continue
            d = me.dist(apply(np.linalg.inv(xform(link, p)), w))
            i = int(np.argmin(d))
            if d[i] < worst[0]:
                worst = (d[i], n, p["W"][1])
    print("%-22s nearest %-16s %6.2f mm (axle z %.0f)" % (title, worst[1], worst[0], worst[2]))
