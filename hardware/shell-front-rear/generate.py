"""Split, removable shell for the assembled chick. All construction in hip mm.
Mesh-native CSG: assembly solids and print orientation share the same geometry.
"""

from pathlib import Path
import numpy as np
import manifold3d as md
import trimesh as tm

from microchick import geometry as P
from microchick.paths import ROOT

TAIL_X, TAIL_Z, TAIL_R, TAIL_HALF = -120.0, -70.0, 10.0, 9.0
M = md.Manifold
SPLIT = -13.0
WALL = 1.26
FACE = 38.0, 64.0
KEEL_X = (-28.0, 18.0)  # hardware/cad/cad_build.py
CREST_Y = (-16.0, 16.0)
PLAD = 1.24e-3


def mesh(s):
    a = s.to_mesh64()
    return tm.Trimesh(a.vert_properties[:, :3], a.tri_verts, process=False)


def box(x0, x1, y0, y1, z0, z1):
    return M.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))


def egg(c, r, n=80):
    return M.sphere(1, n).scale(r).translate(c)


def norm(a):
    return a / np.linalg.norm(a, axis=-1, keepdims=True)


def frame(p, n):
    w = norm(np.array(n, float))
    u = norm(np.cross([0, 0, 1] if abs(w[2]) < 0.85 else [0, 1, 0], w))
    return np.column_stack((u, np.cross(w, u), w, p))


def rod(p, n, start, end, r, tip=-1, sides=64):
    return (
        M.cylinder(end - start, r, tip, sides)
        .translate((0, 0, start))
        .transform(frame(p, n))
    )


def window(c, w, h, r, depth, side=False):
    """Round-ended opening normal to X or Y."""
    cuts = []
    for x in (-w / 2 + r, w / 2 - r):
        for z in (-h / 2 + r, h / 2 - r):
            cuts.append(rod([x, 0, z], [0, 1, 0], -depth / 2, depth / 2, r, sides=40))
    a = M.batch_hull(cuts)
    return (a if side else a.rotate((0, 0, 90))).translate(c)


def keel(x, y):
    c, r = np.array(P.EGG_C), np.array(P.EGG_R)
    p = np.array(
        [x, y, c[2] - r[2] * np.sqrt(1 - ((x - c[0]) / r[0]) ** 2 - (y / r[1]) ** 2)]
    )
    return p, norm((c - p) / r**2)


def button(p, n):
    # M3x8 socket button heads, flat annular bearing seat.
    return rod(p, n, -22, 0, 3.8) + rod(p, n, 0, 12, 1.8)


def surface(v):
    # One convex profile beneath the tuft, fuller at the back to clear both knees.
    x, y, z = v.T
    e = np.where(x >= 0, 2.12, 2.90)
    xy = np.hypot(x, y)
    scale = xy / np.maximum(1e-15, (abs(x) ** e + abs(y) ** e) ** (1 / e))
    lat = (xy**2.22 + abs(z) ** 2.22) ** (-1 / 2.22)
    X = SPLIT + x * np.where(x >= 0, 93.0, 99.0) * scale * lat
    Y = y * 85.5 * scale * lat
    Z = 27 + z * 109 * lat
    # Hollow wings: raised on the same skin, no separate posts by the legs.
    a, b = X + 15 - 0.33 * (Z - 4), Z - 4
    rr = (a / 34) ** 2 + (b / 42) ** 2
    relief = np.sqrt(np.maximum(0.0, 1 - rr))
    Y += np.sign(Y) * 17.0 * (np.sqrt(relief**2 + 0.0225) - 0.15)
    return np.column_stack((X, Y, Z))


def skin():
    sphere = M.sphere(1, 336)

    def offset(v):
        u = norm(
            np.cross(v, np.where((abs(v[:, 2]) > 0.9)[:, None], [0, 1, 0], [0, 0, 1]))
        )
        w = np.cross(v, u)

        # Smooth the inner return around the feather line to avoid undercuts.
        def d(a):
            return surface(norm(v + 0.035 * a)) - surface(norm(v - 0.035 * a))

        n = norm(np.cross(d(u), d(w)))
        a = surface(v)
        t = WALL + 0.75 * np.clip(1 - abs(a[:, 0] - SPLIT) / 7, 0, 1)
        return a - n * t[:, None]

    outside = sphere.warp_batch(surface)
    inside = sphere.warp_batch(offset)
    return outside, inside


def face_datum(y, z):
    def front(y, z):
        ry = 85.5 * (1 - abs((z - 27) / 109) ** 2.22) ** (1 / 2.22)
        return SPLIT + (93 / 85.5) * (ry**2.12 - abs(y) ** 2.12) ** (1 / 2.12)

    p = np.array([front(y, z), y, z])
    n = norm(
        np.array(
            [1, (p[0] - front(y + 0.01, z)) * 100, (p[0] - front(y, z + 0.01)) * 100]
        )
    )
    return p, n


def face_parts(shell):
    detail = {}
    for s in (1, -1, 0):
        p, n = face_datum(s * FACE[0], FACE[1]) if s else face_datum(0, 48)
        depth, radius, opening = (4.35, 20.0, 16.9) if s else (2.25, 10.6, 5.5)
        seat = p - depth * n
        # Annular mounting land. The decoration can be removed without cutting the shell.
        outer = rod(seat, n, -2.4, 3.0, radius + 1.55, sides=112)
        bore = rod(seat, n, -12, 14, opening, sides=112)
        recess = rod(seat, n, 0, 18, radius + 0.32, sides=112)
        shell = (shell + outer) - (bore + recess)
        if s:
            cap = egg((0, 0, 2.5), (radius, radius, 6), 112) ^ box(
                -22, 22, -22, 22, 2.5, 10
            )
            cap += rod((0, 0, 0), (0, 0, 1), 0, 2.5, radius, sides=112)
            # A hollow back, with a solid rim for thin double-sided tape.
            cap -= egg((0, 0, 1.8), (16.7, 16.7, 5), 88)
            cap -= rod((0, 0, 0), (0, 0, 1), -2, 1.8, 16.7, sides=88)
            name = "eye_L" if s > 0 else "eye_R"
        else:
            # Soft diamond beak with a flat rear attachment disc.
            def bill(v):
                x, y, z = v.T
                k = (abs(x) ** 1.52 + abs(y) ** 1.52 + abs(z) ** 1.65) ** (-1 / 1.55)
                return np.column_stack((x * k * 14.6, y * k * 10.8, z * k * 13.0 + 5.0))

            cap = M.sphere(1, 96).warp_batch(bill) ^ box(-17, 17, -14, 14, 3.15, 23)
            cap += rod((0, 0, 0), (0, 0, 1), 0, 4, radius, sides=96)
            name = "beak"
        detail[name] = (cap.translate((0, 0, 0.18)).transform(frame(seat, n)), cap)
    return shell, detail


def tail(dr):
    # A transverse roll under two short feathers. The lowest tangent is on
    # the roll, not on the decorative tips. Keep the root open to the cavity.
    end = rod(
        (TAIL_X, 0, TAIL_Z), (0, 1, 0), -TAIL_HALF, TAIL_HALF, TAIL_R - dr, sides=112
    )
    for sign in (-1, 1):
        end += egg((TAIL_X, sign * TAIL_HALF, TAIL_Z), (TAIL_R - dr,) * 3, 80)
    root = egg((-76, 0, -42), np.array([13, 26, 24]) - dr)
    foot = M.batch_hull([root, end])
    for sign in (-1, 1):
        tip = egg((-121, sign * 12, -36), np.array([13, 11, 14]) - dr)
        foot += M.batch_hull(
            [root, tip, egg((-111, sign * 10, -54), np.array([15, 12, 14]) - dr)]
        )
    return foot


def parts():
    outside, inside = skin()
    body = (outside + tail(0)) - (inside + tail(2.1))
    # Two longitudinal ribs join the root to the rear keel lands.
    ribs = box(-84, -33.8, 5, 9, -95, -51)
    lining = outside - inside.scale((0.963, 0.953, 0.96)).translate((-0.48, 0, 1.08))
    body += (lining ^ (ribs + ribs.mirror((0, 1, 0)))) - egg(
        P.EGG_C, np.array(P.EGG_R) - 0.4, 192
    )
    # Preserve the curved seating land and non-parallel screw axes of the printed keel.
    stop = egg(P.EGG_C, np.array(P.EGG_R) - P.SHELL_T + 0.06, 256)
    for x in KEEL_X:
        for y in (-7.0, 7.0):
            p, n = keel(x, y)
            pad = (rod(p, n, -15, 6, 6.0) ^ outside) - stop
            body = (body + pad) - button(p - 0.75 * n, n)
    # Wheel arches and the calf exits are open across the parting plane.
    arch = rod((1, 0, -70), (0, 1, 0), 62, 123, 39.6, sides=144)
    motor = rod((1, 0, -70), (0, 1, 0), 43, 52, 28.5, sides=144)
    flare = rod((1, 0, -70), (0, 1, 0), 52, 62, 28.5, 39.6, sides=144)
    exit_cut = M.batch_hull(
        [rod((x, 54, 0), (0, 0, 1), -100, -12, 11.0) for x in (-70, 6)]
    )
    for cut in (arch + flare + motor, exit_cut):
        body = body - cut - cut.mirror((0, 1, 0))
    # K1 USB-A leads leave at +Y. Rear access to XT30 and balance connector.
    body -= window((-17, 79, 85), 54, 30, 7, 80, side=True)
    body -= window((-98, 0, 27), 52, 43, 10, 61)
    for z, w in [(75, 54), (84, 47), (93, 38), (102, 26)]:
        body -= window((-93, 0, z), w, 4.6, 2.29, 82)
    body, detail = face_parts(body)
    # Three petals on the parting face. Two screws from behind lock the halves together.
    tuft = egg((SPLIT, 0, 143), (10.5, 11, 19))
    for s in (-1, 1):
        tuft += (
            M.sphere(1, 80)
            .scale((9, 9, 17))
            .rotate((-s * 36, 0, 0))
            .translate((SPLIT, s * 16, 140.5))
        )
    body += tuft
    front, rear = body.split_by_plane((1, 0, 0), SPLIT)
    for y in CREST_Y:
        p, n = (SPLIT, y, 141), (1, 0, 0)
        front -= rod(p, n, -1, 6.9, 2.05)
        rear -= button((SPLIT - 2.9, y, 141), n)
    return {"front": front, "rear": rear}, detail


def orient(s, front):
    a = s.translate((-SPLIT, 0, 0)).rotate((0, -90 if front else 90, 0))
    b = np.array(a.bounding_box()).reshape(2, 3)
    return a.translate((-b[:, 0].mean(), -b[:, 1].mean(), -b[0, 2])).rotate((0, 0, 90))


def write_part(path, a):
    a = a.remove_degenerates()
    assert a.status() == md.Error.NoError
    t = mesh(a)
    path.parent.mkdir(parents=True, exist_ok=True)
    t.export(path)
    check = tm.load_mesh(path)
    print(
        path.name,
        "mm",
        check.extents.round(2),
        "PLA g",
        round(check.volume * PLAD, 2),
        "closed",
        check.is_volume,
        "bodies",
        check.body_count,
        "faces",
        len(check.faces),
        flush=True,
    )
    assert check.is_volume and check.body_count == 1


KEY_Y = 92.0
KEY_Z = 8.0
KEY_DEPTH = 6.7


def key():
    # 12 x 10 x 3. Flat for printing, both ends tapered for mating.
    middle = box(-4.9, 4.9, -1.5, 1.5, -5.0, 5.0)
    tip = box(5.85, 6.0, -0.65, 0.65, -4.0, 4.0)
    return M.batch_hull([middle, tip, tip.mirror((1, 0, 0))])


def generate(out):
    halves, detail = parts()
    X = SPLIT
    outer, _ = skin()
    pad = box(X - 10.0, X + 10.0, 88.0, 105.0, 0.0, 16.0) ^ outer
    pocket = box(
        X - KEY_DEPTH, X + KEY_DEPTH, KEY_Y - 1.8, KEY_Y + 1.8, KEY_Z - 5.8, KEY_Z + 5.8
    )
    # Pitch each blind end so that the slicer need not plant support inside the slot.
    ridge = box(
        X - KEY_DEPTH - 1.75,
        X + KEY_DEPTH + 1.75,
        KEY_Y - 0.15,
        KEY_Y + 0.15,
        KEY_Z - 4.15,
        KEY_Z + 4.15,
    )
    pocket = M.batch_hull([pocket, ridge])
    # Lead-in at the mouth. 0.3 mm play each side, extra freedom vertically.
    throat = box(
        X - 0.06, X + 0.06, KEY_Y - 2.35, KEY_Y + 2.35, KEY_Z - 6.35, KEY_Z + 6.35
    )
    pocket += M.batch_hull(
        [
            throat,
            box(X - 0.65, X + 0.65, KEY_Y - 1.8, KEY_Y + 1.8, KEY_Z - 5.8, KEY_Z + 5.8),
        ]
    )
    pad = pad + pad.mirror((0, 1, 0))
    pocket = pocket + pocket.mirror((0, 1, 0))
    for name, base in halves.items():
        front = name == "front"
        half = (
            box(X, 120, -120, 120, -120, 180)
            if front
            else box(-160, X, -120, 120, -120, 180)
        )
        piece = (base + (pad ^ half)) - pocket
        write_part(out / f"{name}.stl", orient(piece, front))
    write_part(out / "key.stl", key().rotate((90, 0, 0)).translate((0, 0, 1.5)))
    for name, k in [("eye_x2", "eye_L"), ("beak", "beak")]:
        write_part(out / f"{name}.stl", detail[k][1])


if __name__ == "__main__":
    generate(Path(ROOT) / "build/shell-front-rear")
