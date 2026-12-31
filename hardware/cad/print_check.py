"""Printability on the voxelised STL, in the print orientation of hardware/cad/print_orient.py:
  - one closed body per part (a second body is a sealed void or a loose piece)
  - bed contact and whether the part stands (centre of mass over the first layer)
  - per layer: islands (start in the air) and overhangs / bridges reaching more than LEDGE mm from the layer below
  - slopes: downward faces flatter than SLOPE_DEG from vertical (a slicer's support angle) whose patch, seen
    from below, is more than SLOPE_W wide (twice its inradius: a 1.3 mm ring lip or a counterbore step passes)
  - every island / overhang / bridge / slope must lie in a support zone that print_orient lists for the part
    (the zones are the support text of the print list)
  - necks: material that parts from the body when every wall is thinned by NECK mm (joined only by a thin sliver)
Run: venv python hardware/cad/print_check.py [--search part] -> build/print_check.json"""
import json
import math
import sys
import numpy as np
import trimesh
from scipy import ndimage, sparse
from scipy.sparse import csgraph
from scipy.spatial import Delaunay
import print_orient as PO

NECK = 0.6            # mm removed from every surface for the neck test (walls under 1.2 mm vanish, slivers part)
LEDGE = 2.0           # mm an overhang may reach from the supported part of its layer
ISLAND = 0.5          # mm2: smaller islands are noise
SLOPE_DEG = 60.0      # overhang angle from vertical that needs support (30 deg above horizontal)
SLOPE_AREA = 2.0      # mm2: smaller sloped patches are noise
SLOPE_W = 3.0         # mm: narrower sloped patches pass (tops of horizontal holes up to ~D6, short lips)
FIRST = 0.4           # mm: a step inside the first two layers is squashed onto the bed, not an overhang
ENCLOSED = 0.6        # share of a region's edge touching supported material (or two separate touches): a bridge
ZONE_SHARE = 0.8      # share of a region that must lie in one listed zone


def solid_grid(mm, pitch):
    """Inside test at voxel centres by z-scanlines (parity of the surface crossings in each column).
    Exact to the sample points, unlike surface voxelisation, which thickens every wall by up to a voxel."""
    lo = mm.bounds[0] - pitch
    n = np.ceil((mm.bounds[1] + pitch - lo) / pitch).astype(int)
    T = mm.triangles
    jit = np.array([0.5 + 1.37e-4, 0.5 + 2.71e-4])                # columns off the mesh's round coordinates
    i0 = np.ceil((T[:, :, :2].min(1) - lo[:2]) / pitch - jit).astype(int)
    i1 = np.floor((T[:, :, :2].max(1) - lo[:2]) / pitch - jit).astype(int)
    w = (i1 - i0 + 1).clip(0)
    cnt = w[:, 0] * w[:, 1]
    keep = np.nonzero(cnt)[0]
    cnt, w0 = cnt[keep], w[keep, 0]
    t = np.repeat(keep, cnt)
    local = np.arange(t.size) - np.repeat(np.cumsum(cnt) - cnt, cnt)
    ix = i0[t, 0] + local % np.repeat(w0, cnt)
    iy = i0[t, 1] + local // np.repeat(w0, cnt)
    px, py = lo[0] + (ix + jit[0]) * pitch, lo[1] + (iy + jit[1]) * pitch
    a, b, c = T[t, 0], T[t, 1], T[t, 2]
    det = (b[:, 1] - c[:, 1]) * (a[:, 0] - c[:, 0]) + (c[:, 0] - b[:, 0]) * (a[:, 1] - c[:, 1])
    ok = np.abs(det) > 1e-12
    det = np.where(ok, det, 1.0)
    l1 = ((b[:, 1] - c[:, 1]) * (px - c[:, 0]) + (c[:, 0] - b[:, 0]) * (py - c[:, 1])) / det
    l2 = ((c[:, 1] - a[:, 1]) * (px - c[:, 0]) + (a[:, 0] - c[:, 0]) * (py - c[:, 1])) / det
    l3 = 1.0 - l1 - l2
    hit = ok & (l1 >= 0) & (l2 >= 0) & (l3 >= 0)
    z = (l1 * a[:, 2] + l2 * b[:, 2] + l3 * c[:, 2])[hit]
    ix, iy = ix[hit], iy[hit]
    k = np.ceil((z - lo[2]) / pitch - 0.5).astype(int)          # first centre above the crossing
    tog = np.zeros(n, np.int16)
    sel = k < n[2]
    np.add.at(tog, (ix[sel], iy[sel], k[sel]), 1)
    par = np.zeros(n[:2], np.int32)
    np.add.at(par, (ix, iy), 1)
    bad_cols = int((par % 2).sum())
    M = (np.cumsum(tog, axis=2) % 2).astype(bool)
    M[par % 2 == 1] = False
    return M, lo, bad_cols


def rot_down(d):
    return trimesh.geometry.align_vectors(np.asarray(d, float) / np.linalg.norm(d), [0, 0, -1.0])


def patch_inradius(mesh, faces, area, res=0.1):
    """Inradius of a face patch projected on the bed plane (sampled, 0.1 mm raster)."""
    sub = mesh.submesh([faces], append=True)
    pts, _ = trimesh.sample.sample_surface_even(sub, int(min(4e5, area / (res * res) * 3)) + 20, radius=res * 0.4)
    ij = np.floor((pts[:, :2] - pts[:, :2].min(0)) / res).astype(int) + 2
    grid = np.zeros(ij.max(0) + 3, bool)
    grid[ij[:, 0], ij[:, 1]] = True
    grid = ndimage.binary_closing(grid, structure=np.ones((3, 3)), iterations=2)
    return float(ndimage.distance_transform_edt(grid).max()) * res


def in_zone(pts, zones):
    for label, b, kind in zones:
        inside = (
            (pts[:, 0] >= b[0] - 0.5)
            & (pts[:, 0] <= b[1] + 0.5)
            & (pts[:, 1] >= b[2] - 0.5)
            & (pts[:, 1] <= b[3] + 0.5)
            & (pts[:, 2] >= b[4] - 0.5)
            & (pts[:, 2] <= b[5] + 0.5)
        )
        if inside.mean() >= ZONE_SHARE:
            return label
    return None


def analyse(name, d, quick=False, zones=()):
    m = trimesh.load("build/stl/%s.stl" % name)
    R = rot_down(d)
    mm = m.copy()
    mm.apply_transform(R)
    mm.apply_translation(-mm.bounds[0])
    ext = mm.extents.max()
    pitch = 0.2 if ext <= 100 else 0.25                       # resolve thin walls near the U joint
    M, lo, bad_cols = solid_grid(mm, pitch)
    k0 = int(np.argmax(M.any((0, 1))))                          # first layer with material = the bed
    M = M[:, :, k0:]
    lo = lo + np.array([0, 0, k0 * pitch])
    shift, Rinv = m_shift(m, R), np.linalg.inv(R)
    def to_robot(idx):
        return trimesh.transform_points(lo + (np.atleast_2d(idx) + 0.5) * pitch + shift, Rinv)
    res = dict(part=name, down=list(map(float, d)), pitch=pitch, odd_columns=bad_cols,
               bodies=sum(1 for b in m.split(only_watertight=False) if abs(b.volume) > 0.1),
               volume_err=round(float(M.sum() * pitch ** 3 / m.volume - 1), 3))
    # bed + stability
    first = M[:, :, 0] | M[:, :, 1]
    pts = np.argwhere(first)
    res["contact_mm2"] = round(float(M[:, :, 0].sum() + M[:, :, 1].sum()) * pitch**2 / 2, 1)  # mean of layers 0 and 1
    stable = False
    if len(pts) >= 3:
        try:
            com_idx = np.floor((mm.center_mass - lo) / pitch)[:2]
            stable = bool(Delaunay(pts[:, :2]).find_simplex(com_idx) >= 0)
        except Exception:
            stable = False
    res["stable"] = stable
    # layers
    cross = ndimage.generate_binary_structure(2, 1)
    needs = []
    ring8 = np.ones((3, 3))
    for k in range(1, M.shape[2]):
        cur = M[:, :, k]
        if not cur.any():
            continue
        sup = ndimage.binary_dilation(M[:, :, k - 1], structure=cross)
        uns = cur & ~sup
        if not uns.any():
            continue
        held = cur & sup
        lab, n = ndimage.label(uns, structure=ring8)
        dist = ndimage.distance_transform_edt(~held) * pitch if held.any() else None
        hold8 = ndimage.binary_dilation(held, structure=ring8)
        for j in range(1, n + 1):
            c = lab == j
            area = c.sum() * pitch ** 2
            ring = c & ~ndimage.binary_erosion(c)
            touch = ring & hold8
            if touch.any():
                far = float(dist[c].max())
                if far <= LEDGE or k * pitch <= FIRST:
                    continue
                pieces = ndimage.label(touch, structure=ring8)[1]
                kind = "bridge" if pieces >= 2 or touch.sum() / max(ring.sum(), 1) >= ENCLOSED else "ledge"
            else:
                if area < ISLAND:
                    continue
                far, kind = None, "island"
            ij = np.argwhere(c)
            if len(ij) > 400:
                ij = ij[np.linspace(0, len(ij) - 1, 400).astype(int)]
            pts = to_robot(np.column_stack([ij, np.full(len(ij), k)]))
            item = dict(kind=kind, z=round(k * pitch, 1), area=round(float(area), 1),
                        at=[round(float(v), 1) for v in pts.mean(0)],
                        box=[round(float(v), 1) for v in np.ravel(np.column_stack([pts.min(0), pts.max(0)]))],
                        zone=in_zone(pts, zones))
            if far is not None:
                item["far"] = round(far, 2)
            needs.append(item)
    # slopes, from the mesh: connected downward faces past SLOPE_DEG, off the bed, wider than LEDGE
    fn, fa, fc = mm.face_normals, mm.area_faces, mm.triangles_center
    over = (-fn[:, 2] > math.sin(math.radians(SLOPE_DEG))) & (fc[:, 2] > FIRST)
    adj = mm.face_adjacency
    keep = over[adj[:, 0]] & over[adj[:, 1]]
    nf = len(fn)
    g = sparse.coo_matrix((np.ones(keep.sum()), (adj[keep, 0], adj[keep, 1])), shape=(nf, nf))
    ncomp, comp = csgraph.connected_components(g, directed=False)
    idx = np.nonzero(over)[0]
    for cid in np.unique(comp[idx]):
        f = idx[comp[idx] == cid]
        area = float(fa[f].sum())
        if area < SLOPE_AREA:
            continue
        width = 2.0 * patch_inradius(mm, f, area)
        if width <= SLOPE_W:
            continue
        sel = f if len(f) <= 400 else f[np.linspace(0, len(f) - 1, 400).astype(int)]
        pts = trimesh.transform_points(fc[sel] + shift, Rinv)
        needs.append(dict(kind="slope", z=round(float(fc[f, 2].min()), 1), area=round(area, 1),
                          at=[round(float(v), 1) for v in pts.mean(0)],
                          box=[round(float(v), 1) for v in np.ravel(np.column_stack([pts.min(0), pts.max(0)]))],
                          zone=in_zone(pts, zones), far=round(width, 1),
                          deg=round(float(np.degrees(np.arcsin(min(1.0, -fn[f, 2].min())))), 0)))
    res["needs"] = needs
    for kind in ("island", "ledge", "bridge", "slope"):
        lst = [r for r in needs if r["kind"] == kind]
        res[kind + "s"] = dict(n=len(lst), area=round(sum(r["area"] for r in lst), 1))
    res["unlisted"] = sorted([r for r in needs if r["zone"] is None], key=lambda r: -r["area"])
    res["zones_used"] = sorted({r["zone"] for r in needs if r["zone"]})
    if not quick:
        edt = ndimage.distance_transform_edt(M) * pitch
        core = edt >= NECK - 1e-6
        lab, n = ndimage.label(core)                         # face neighbours only: corner touches do not join
        sizes = ndimage.sum(core, lab, range(1, n + 1)) * pitch ** 3 if n else []
        order = np.argsort(sizes)[::-1]
        necks = []
        for j in order[1:]:
            if sizes[j] < 20.0:
                break
            ij = np.argwhere(lab == j + 1).mean(0)
            necks.append(dict(volume=round(float(sizes[j]), 1), at=[round(float(v), 1) for v in to_robot(ij)[0]]))
        res["necks"] = necks
    return res


def m_shift(m, R):
    mm = m.copy()
    mm.apply_transform(R)
    return mm.bounds[0]


def main():
    man = json.load(open("build/manifest.json"))
    printed = [p["name"] for p in man["parts"] if p["kind"] == "printed"]
    if "--search" in sys.argv:
        name = sys.argv[sys.argv.index("--search") + 1]
        for d in ((1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1)):
            r = analyse(name, d, quick=True)
            print(
                "%s down %-12s contact %7.1f stable %-5s islands %6.1f ledges %6.1f bridges %6.1f mm2 (max reach %s)"
                % (
                    name,
                    d,
                    r["contact_mm2"],
                    r["stable"],
                    r["islands"]["area"],
                    r["ledges"]["area"],
                    r["bridges"]["area"],
                    max([x.get("far", 0) for x in r["needs"]], default=0),
                ),
                flush=True,
            )
        return
    twins = {n for n in printed if n.endswith("_r") or "_r_" in n}
    out, bad = [], 0
    only = sys.argv[sys.argv.index("--only") + 1].split(",") if "--only" in sys.argv else None
    for name in printed:
        if only and name not in only:
            continue
        if name in twins and not name.startswith("chassis"):
            continue                          # mirror image of the left part
        key, d, bed, sup, zones = PO.lookup(name)
        r = analyse(name, d, zones=zones)
        r["bed"], r["supports"] = bed, sup
        flags = []
        if r["bodies"] != 1:
            flags.append("%d bodies (sealed void or loose piece)" % r["bodies"])
        if r["odd_columns"] > 0.001 * r["contact_mm2"] / r["pitch"] ** 2 + 20 or abs(r["volume_err"]) > 0.03:
            flags.append("voxel grid off: %d odd columns, volume %+.1f%%" % (r["odd_columns"], 100 * r["volume_err"]))
        if r["contact_mm2"] < 20 and "brim" not in sup:
            flags.append("only %.1f mm2 on the bed and no brim in the list" % r["contact_mm2"])
        if not r["stable"] and not zones and "brim" not in sup:
            flags.append("does not stand on its first layer and the list gives no supports or brim")
        for u in r["unlisted"][:3]:
            flags.append(
                "%s %.1f mm2 at %s (print z %.1f) not in the support list" % (u["kind"], u["area"], u["at"], u["z"])
            )
        if len(r["unlisted"]) > 3:
            flags.append("+%d more unlisted" % (len(r["unlisted"]) - 3))
        if r["necks"]:
            flags.append("neck: %s" % r["necks"][:3])
        r["flags"] = flags
        bad += bool(flags)
        out.append(r)
        print(
            "%-4s %-14s bodies %d contact %7.1f stable %-5s islands %3d/%6.1f  ledges %3d/%6.1f  bridges %3d/%6.1f  "
            "slopes %3d/%7.1f mm2  necks %d  zones %s | %s"
            % (
                "BAD" if flags else "OK",
                name,
                r["bodies"],
                r["contact_mm2"],
                r["stable"],
                r["islands"]["n"],
                r["islands"]["area"],
                r["ledges"]["n"],
                r["ledges"]["area"],
                r["bridges"]["n"],
                r["bridges"]["area"],
                r["slopes"]["n"],
                r["slopes"]["area"],
                len(r["necks"]),
                "/".join(r["zones_used"]) or "-",
                "; ".join(flags),
            ),
            flush=True,
        )
        if "--dump" in sys.argv:
            for u in sorted(r["needs"], key=lambda u: -u["area"])[:40]:
                print(
                    "        %-6s z %5.1f %7.1f mm2 reach %-5s box %s  zone %s"
                    % (u["kind"], u["z"], u["area"], u.get("far", "-"), u["box"], u["zone"]),
                    flush=True,
                )
    json.dump(out, open("build/print_check.json", "w"), indent=1)
    print("PRINT CHECK: %d parts, %d flagged" % (len(out), bad), flush=True)


if __name__ == "__main__":
    main()
