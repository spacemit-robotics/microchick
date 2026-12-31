"""Assembly paths: a group of parts arrives along a straight direction d into its final place.
Column test on surface samples: in each column parallel to d, the group's leading point sweeps everything
behind it; any fixed-part sample there is a collision. Reports penetration depth (mm) per part pair.
Run with the venv python + PYTHONPATH=build/pylib (rtree not needed here)."""
import json
import numpy as np
import trimesh
from scipy.ndimage import maximum_filter
from scipy.spatial import cKDTree
LAT = 0.25        # flagged points farther than this sideways from any sweeping group sample are near misses
man = json.load(open("build/manifest.json"))
names = [p["name"] for p in man["parts"]]
mesh = {n: trimesh.load("build/stl/%s.stl" % n) for n in names}
SKIP = {tuple(sorted(p[:2])) for p in man.get("fits", []) + man.get("press_fits", [])}
G = 0.15          # column size, mm
TOL = 0.4         # contact / grid allowance, mm
rng = np.random.default_rng(1)


def pts(n):
    m = mesh[n]
    k = int(min(4e6, max(2e4, 3.0 * m.area / G ** 2)))
    p, _ = trimesh.sample.sample_surface(m, k, seed=int(rng.integers(1e9)))
    return np.vstack([p, m.vertices])


def pick(prefixes, exclude=()):
    return [n for n in names if any(n.startswith(p) for p in prefixes) and n not in exclude]


def run(label, group, fixed, d):
    d = np.asarray(d, float)
    d /= np.linalg.norm(d)
    u = np.cross(d, [0, 0, 1.0] if abs(d[2]) < 0.9 else [1.0, 0, 0])
    u /= np.linalg.norm(u)
    v = np.cross(d, u)
    P = {n: pts(n) for n in group + fixed}
    allg = np.vstack([P[n] for n in group])
    gu, gv, gh = allg @ u, allg @ v, allg @ d
    u0, v0 = gu.min() - 1, gv.min() - 1
    nu, nv = int((gu.max() - u0) / G) + 3, int((gv.max() - v0) / G) + 3
    hmax = np.full((nu, nv), -np.inf)
    np.maximum.at(hmax, (((gu - u0) / G).astype(int), ((gv - v0) / G).astype(int)), gh)
    near = maximum_filter(hmax, size=3, mode="constant", cval=-np.inf)
    hmax = np.where(np.isfinite(hmax), hmax, near)        # fill empty cells only: lateral resolution ~ one cell
    res, near, tree = [], [], None
    for f in fixed:
        if any(tuple(sorted((g, f))) in SKIP for g in group):
            continue                       # sliding / press fit by construction (listed in the manifest)
        q = P[f]
        iu, iv = ((q @ u - u0) / G).astype(int), ((q @ v - v0) / G).astype(int)
        ok = (iu >= 0) & (iu < nu) & (iv >= 0) & (iv < nv)
        if not ok.any():
            continue
        pen = np.full(len(q), -np.inf)
        pen[ok] = hmax[iu[ok], iv[ok]] - (q[ok] @ d)
        flag = np.where(pen > TOL)[0]
        if len(flag) == 0:
            continue
        # refine: sideways distance from each flagged point to the nearest group sample that passes it
        if tree is None:
            tree = cKDTree(np.c_[gu, gv])
        qq = q[flag]
        lat = np.full(len(flag), np.inf)
        for j, nb in enumerate(tree.query_ball_point(np.c_[qq @ u, qq @ v], r=1.0)):
            nb = np.asarray(nb, int)
            if len(nb):
                nb = nb[gh[nb] > (qq[j] @ d) + TOL]
            if len(nb):
                lat[j] = np.min(np.hypot(gu[nb] - qq[j] @ u, gv[nb] - qq[j] @ v))
        real = lat < LAT
        if real.any():
            k = flag[real][int(np.argmax(pen[flag][real]))]
            res.append((f, round(float(pen[k]), 2), [round(float(c), 1) for c in q[k]], int(real.sum())))
        else:
            near.append((f, round(float(lat.min()), 2)))
    res.sort(key=lambda r: -r[1])
    print("%-34s %s %s" % (label, "clear" if not res else "", ("(closest sideways: " + ", ".join(
        "%s %.2f mm" % x for x in near) + ")") if near else ""), flush=True)
    for f, pen, at, cnt in res[:12]:
        print("    hits %-22s depth %6.2f mm at %s (%d samples)" % (f, pen, at, cnt), flush=True)
    return dict(label=label, group=group, d=list(d), hits=res, near=near)


out = []
chassis = pick(
    ["chassis_", "j3507", "imu_dm_l1", "usb_c_imu_plug", "speaker_mic", "battery_strap"]
)  # strap threaded first
body_fixed = pick(
    [
        "shell_lower",
        "power_button",
        "eye_holder",
        "eye_lcd",
        "camera",
        "beak",
        "magnet_hatch",
        "steel_disc_hatch",
        "tail_hatch",
    ]
)
out.append(run("chassis down into the body", chassis, body_fixed, (0, 0, -1)))
# the strap is threaded but still open (slack, soft) when the pack goes in; it is closed over the pack afterwards
out.append(
    run(
        "battery down onto its floor",
        ["battery_6s850"],
        [n for n in chassis + body_fixed if n != "battery_strap"],
        (0, 0, -1),
    )
)
tray = pick(["head_tray", "magnet_post", "usb_can", "k1_muse_pi_pro"])
out.append(run("head tray down onto the mast", pick(["head_tray", "magnet_post", "usb_can"]),
               chassis + body_fixed + ["battery_6s850", "buck_switch_xt30"], (0, 0, -1)))
out.append(
    run(
        "K1 down onto the tray",
        ["k1_muse_pi_pro"],
        chassis + body_fixed + ["battery_6s850", "buck_switch_xt30"] + pick(["head_tray", "magnet_post", "usb_can"]),
        (0, 0, -1),
    )
)
inside = chassis + body_fixed + tray + ["battery_6s850", "buck_switch_xt30"]
out.append(run("left pocket wall in along -y", pick(["pocket_l"]), inside, (0, -1, 0)))
legs_fixed = inside + pick(["pocket_"])
out.append(run("left thigh in along -y", ["thigh_l"], legs_fixed, (0, -1, 0)))
out.append(run("left link in along -y", ["link_l"], legs_fixed + ["thigh_l"], (0, -1, 0)))
out.append(
    run("left U shoulder + washer along -y", ["washer_u_l", "pin_u_l"], legs_fixed + ["thigh_l", "link_l"], (0, -1, 0))
)
wheel = pick(["calf_l", "h3510_stator_l", "h3510_plug_l", "h3510_rotor_l", "hub_l", "tyre_l"])
out.append(
    run(
        "left calf + wheel module along -y",
        wheel,
        legs_fixed + ["thigh_l", "link_l", "pin_u_l", "washer_u_l"],
        (0, -1, 0),
    )
)
out.append(
    run(
        "left K / C shoulder screws along -y",
        ["pin_k_l", "pin_c_l"],
        legs_fixed + ["thigh_l", "link_l"] + wheel,
        (0, -1, 0),
    )
)
legs = pick(["thigh_", "link_", "pin_", "washer_", "calf_", "h3510_", "hub_", "tyre_"])
out.append(run("left wing in along -y", ["wing_l"], legs_fixed + legs, (0, -1, 0)))
cap = pick(["shell_upper", "magnet_head", "tuft"])
out.append(run("cap down onto the body (= lift off)", cap, legs_fixed + legs + pick(["wing_"]), (0, 0, -1)))
json.dump(out, open("build/path_sweep.json", "w"), indent=1)
print("PATH SWEEP: %d moves, %d with hits" % (len(out), sum(1 for o in out if o["hits"])), flush=True)
