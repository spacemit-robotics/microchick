"""Exact point-to-mesh distance + inside test (numpy, chunked)."""
import numpy as np


def closest_pt_tri(p, a, b, c):
    """p (N,3); a,b,c (N,3) -> closest points (N,3). Ericson, vectorised."""
    ab, ac, ap = b - a, c - a, p - a
    d1, d2 = (ab * ap).sum(1), (ac * ap).sum(1)
    bp = p - b
    d3, d4 = (ab * bp).sum(1), (ac * bp).sum(1)
    cp = p - c
    d5, d6 = (ab * cp).sum(1), (ac * cp).sum(1)
    va = d3 * d6 - d5 * d4
    vb = d5 * d2 - d1 * d6
    vc = d1 * d4 - d3 * d2
    out = np.empty_like(p)
    done = np.zeros(len(p), bool)
    def put(mask, val):
        m = mask & ~done
        out[m] = val[m]
        done[m] = True

    put((d1 <= 0) & (d2 <= 0), a)
    put((d3 >= 0) & (d4 <= d3), b)
    v = np.where(d1 - d3 != 0, d1 / np.where(d1 - d3 != 0, d1 - d3, 1), 0)
    put((vc <= 0) & (d1 >= 0) & (d3 <= 0), a + ab * v[:, None])
    put((d6 >= 0) & (d5 <= d6), c)
    w = np.where(d2 - d6 != 0, d2 / np.where(d2 - d6 != 0, d2 - d6, 1), 0)
    put((vb <= 0) & (d2 >= 0) & (d6 <= 0), a + ac * w[:, None])
    den = (d4 - d3) + (d5 - d6)
    w2 = np.where(den != 0, (d4 - d3) / np.where(den != 0, den, 1), 0)
    put((va <= 0) & ((d4 - d3) >= 0) & ((d5 - d6) >= 0), b + (c - b) * w2[:, None])
    s = va + vb + vc
    s = np.where(s != 0, s, 1)
    v2, w3 = vb / s, vc / s
    put(np.ones(len(p), bool), a + ab * v2[:, None] + ac * w3[:, None])
    return out


class Mesh:
    def __init__(self, tris):
        self.t = tris
        self.lo, self.hi = tris.min(1), tris.max(1)
        self.bmin, self.bmax = tris.reshape(-1, 3).min(0), tris.reshape(-1, 3).max(0)

    def dist(self, pts, reach=8.0):
        """Signed surface distance, capped at reach. Negative values indicate penetration."""
        pts = np.asarray(pts, float)
        d = np.full(len(pts), reach)
        near = np.all((pts > self.bmin - reach) & (pts < self.bmax + reach), 1)
        if not near.any():
            return d
        # Keep the original solid bounds for containment. An upward ray can
        # hit any triangle above the query, so only limit its x/y extent.
        pad = max(reach, 0.014)  # include the ray offset even at very small search radii
        low, high = pts[near].min(0) - pad, pts[near].max(0) + pad
        keep = (
            (self.lo[:, 0] < high[0]) & (self.hi[:, 0] > low[0]) & (self.lo[:, 1] < high[1]) & (self.hi[:, 1] > low[1])
        )
        lo, hi, tris = self.lo[keep], self.hi[keep], self.t[keep]
        for i in np.nonzero(near)[0]:
            p = pts[i]
            m = np.all((lo < p + reach) & (hi > p - reach), 1)
            if not m.any():
                continue
            t = tris[m]
            q = closest_pt_tri(np.repeat(p[None], len(t), 0), t[:, 0], t[:, 1], t[:, 2])
            d[i] = min(reach, np.sqrt(((q - p) ** 2).sum(1)).min())
        inside = np.zeros(len(pts), bool)
        box = np.all((pts > self.bmin) & (pts < self.bmax), 1)
        for i in np.nonzero(box)[0]:
            p = pts[i] + np.array([0.01373, 0.00719, 0.0])   # off any mesh edge
            m = (lo[:, 0] <= p[0]) & (hi[:, 0] >= p[0]) & (lo[:, 1] <= p[1]) & (hi[:, 1] >= p[1]) & (hi[:, 2] >= p[2])
            t = tris[m]
            if not len(t):
                continue
            # ray +z: barycentric test in x-y, z of hit above p
            a, b, c = t[:, 0], t[:, 1], t[:, 2]
            v0, v1 = b - a, c - a
            den = v0[:, 0] * v1[:, 1] - v1[:, 0] * v0[:, 1]
            ok = np.abs(den) > 1e-12
            px, py = p[0] - a[:, 0], p[1] - a[:, 1]
            u = np.where(ok, (px * v1[:, 1] - v1[:, 0] * py) / np.where(ok, den, 1), -1)
            v = np.where(ok, (v0[:, 0] * py - px * v0[:, 1]) / np.where(ok, den, 1), -1)
            hit = ok & (u >= 0) & (v >= 0) & (u + v <= 1)
            z = a[:, 2] + u * v0[:, 2] + v * v1[:, 2]
            inside[i] = (hit & (z > p[2])).sum() % 2 == 1
        d[inside] = -d[inside]
        return d
