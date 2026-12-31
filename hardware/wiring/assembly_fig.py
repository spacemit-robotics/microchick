"""Assembly flow of the printed skeleton (left side shown, right mirrored) -> out/assembly.png
Exploded views straight from resources/meshes + the fastener list in hardware/reference/manifest.json (positions,
axes, lengths).
Own z-buffer renderer (numpy): orthographic, flat shading, silhouette / crease edges."""
import os
import sys
import math
import numpy as np
from multiprocessing import Pool
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from adapters import BUCK, board
from figure_font import setup_font
import wlib

setup_font()

P, S, FAST = wlib.P, wlib.S0, wlib.MAN["fasteners"]

GREY, DARK, LEG = (0.82, 0.84, 0.87), (0.36, 0.37, 0.41), (0.63, 0.65, 0.69)
NEW, RED, WASH = (1.0, 0.62, 0.20), (0.88, 0.10, 0.10), (1.0, 0.90, 0.25)
TYRE, PCB, BLUE, BATT = (0.22, 0.22, 0.24), (0.20, 0.58, 0.32), (0.20, 0.42, 0.85), (0.35, 0.45, 0.75)
TXT_RED, TXT = "#c81010", "#222222"
X, Y, Z = np.eye(3)


def T(name, d=(0, 0, 0)):
    return wlib.load_stl(name) + np.asarray(d, float)


def frustum(p0, ax, r0, r1, L, n=20):
    p0, ax = np.asarray(p0, float), np.asarray(ax, float) / np.linalg.norm(ax)
    t = np.cross(ax, Z if abs(ax[2]) < 0.9 else X)
    t /= np.linalg.norm(t)
    b = np.cross(ax, t)
    a = np.linspace(0, 2 * math.pi, n, endpoint=False)
    d = np.outer(np.cos(a), t) + np.outer(np.sin(a), b)
    r0_, r1_, p1 = p0 + r0 * d, p0 + ax * L + r1 * d, p0 + ax * L
    out = []
    for i in range(n):
        j = (i + 1) % n
        out += [[r0_[i], r0_[j], r1_[j]], [r0_[i], r1_[j], r1_[i]], [p0, r0_[j], r0_[i]], [p1, r1_[i], r1_[j]]]
    return np.array(out)


def screws(prefix, d=(0, 0, 0)):
    """Meshes + seated head centres of every left-side fastener whose name starts with prefix, shifted by d."""
    d = np.asarray(d, float)
    tris, tops = [], []
    for f in FAST:
        if not f["name"].startswith(prefix):
            continue
        top, ax = np.array(f["top"]) + d, np.array(f["axis"])
        hd, hh = f["head"]
        r = f["d"] / 2
        if f["kind"] == "csk":
            tris += [frustum(top, ax, hd / 2, r, hh), frustum(top + ax * hh, ax, r, r, f["L"] - hh)]
        else:
            tris += [frustum(top, ax, hd / 2, hd / 2, hh), frustum(top + ax * hh, ax, r, r, f["L"])]
        tops.append(np.array(f["top"]))
    return np.concatenate(tris), np.array(tops)


def mirror(t):
    return t * np.array([1.0, -1.0, 1.0])


def basis(elev, azim):
    e, a = math.radians(elev), math.radians(azim)
    v = np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])
    r = np.cross(Z, v)
    r /= np.linalg.norm(r)
    return r, np.cross(v, r), v


def render(objs, elev, azim, frame=None, ppm=6.0, ss=2, pad=6.0, asp=0.96):
    R, U, V = basis(elev, azim)
    s = ppm * ss
    pts = np.concatenate([t.reshape(-1, 3) for t, _ in objs]) if frame is None else np.asarray(frame, float)
    x0, x1 = (pts @ R).min() - pad, (pts @ R).max() + pad
    y0, y1 = (pts @ U).min() - pad, (pts @ U).max() + pad
    w, h = x1 - x0, y1 - y0                                 # pad to the common aspect (width / height)
    if w < asp * h:
        x0, x1 = x0 - (asp * h - w) / 2, x1 + (asp * h - w) / 2
    else:
        y0, y1 = y0 - (w / asp - h) / 2, y1 + (w / asp - h) / 2
    s = s * min(1.0, 230.0 / (y1 - y0))                     # big panels: fewer px per mm, same pixel size
    W, H = int((x1 - x0) * s) // ss * ss, int((y1 - y0) * s) // ss * ss
    zb = np.full((H, W), -1e9)
    idb = np.full((H, W), -1, np.int16)
    nb = np.zeros((H, W, 3), np.float32)
    for oi, (t, _) in enumerate(objs):
        n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
        ln = np.linalg.norm(n, axis=1)
        ok = ln > 1e-9
        t, n = t[ok], n[ok] / ln[ok, None]
        n = n * np.where(n @ V < 0, -1.0, 1.0)[:, None]
        sx, sy, sz = (t @ R - x0) * s, (y1 - t @ U) * s, t @ V
        lo_x = np.clip(np.floor(sx.min(1)).astype(int), 0, W - 1)
        hi_x = np.clip(np.ceil(sx.max(1)).astype(int), 0, W - 1)
        lo_y = np.clip(np.floor(sy.min(1)).astype(int), 0, H - 1)
        hi_y = np.clip(np.ceil(sy.max(1)).astype(int), 0, H - 1)
        vis = (sx.max(1) >= 0) & (sx.min(1) <= W) & (sy.max(1) >= 0) & (sy.min(1) <= H)
        for k in np.nonzero(vis)[0]:
            (ax_, bx, cx), (ay, by, cy), (az, bz, cz) = sx[k], sy[k], sz[k]
            det = (by - cy) * (ax_ - cx) + (cx - bx) * (ay - cy)
            if abs(det) < 1e-9:
                continue
            px = np.arange(lo_x[k], hi_x[k] + 1) + 0.5
            py = (np.arange(lo_y[k], hi_y[k] + 1) + 0.5)[:, None]
            l0 = ((by - cy) * (px - cx) + (cx - bx) * (py - cy)) / det
            l1 = ((cy - ay) * (px - cx) + (ax_ - cx) * (py - cy)) / det
            l2 = 1.0 - l0 - l1
            z = l0 * az + l1 * bz + l2 * cz
            sub = (slice(lo_y[k], hi_y[k] + 1), slice(lo_x[k], hi_x[k] + 1))
            m = (l0 >= -1e-4) & (l1 >= -1e-4) & (l2 >= -1e-4) & (z > zb[sub])
            if m.any():
                zb[sub][m] = z[m]
                idb[sub][m] = oi
                nb[sub][m] = n[k]
    light = V + 0.45 * U - 0.35 * R
    light /= np.linalg.norm(light)
    shade = 0.50 + 0.50 * np.clip(nb @ light, 0, 1)
    cols = np.array([c for _, c in objs] + [(1, 1, 1)], float)
    img = cols[idb] * shade[..., None]
    img[idb < 0] = 1.0
    edge = np.zeros((H, W), bool)
    for dy, dx in ((0, 1), (1, 0)):
        a = (slice(0, H - dy), slice(0, W - dx))
        b = (slice(dy, H), slice(dx, W))
        both = (idb[a] >= 0) & (idb[b] >= 0)
        e = (idb[a] != idb[b]) | (both & ((np.abs(zb[a] - zb[b]) > 1.2) | ((nb[a] * nb[b]).sum(-1) < 0.80)))
        edge[a] |= e
        edge[b] |= e
    img[edge] *= 0.22
    img = img.reshape(H // ss, ss, W // ss, ss, 3).mean((1, 3)) if H % ss == 0 and W % ss == 0 else \
        img[:H // ss * ss, :W // ss * ss].reshape(H // ss, ss, W // ss, ss, 3).mean((1, 3))
    return img, (x0, x0 + (W // ss) * ss / s, y1 - (H // ss) * ss / s, y1), (R, U)


def box(x0, x1, y0, y1, z0, z1):
    c = np.array([[x, y, z] for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)])
    q = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    return np.array([[c[a], c[b], c[d]] for a, b, d, e in q] + [[c[a], c[d], c[e]] for a, b, d, e in q])


def base(extra=()):
    return [(T("chassis_l"), GREY), (T("chassis_r"), GREY), (T("j3507_l"), DARK), (T("j3507_r"), DARK)] + list(extra)


def wheel(d, new=False):
    c = NEW if new else LEG
    return [
        (T("calf_l", d), c),
        (T("h3510_stator_l", d), DARK),
        (T("h3510_rotor_l", d), DARK),
        (T("h3510_plug_l", d), BLUE),
        (T("hub_l", d), LEG),
        (T("tyre_l", d), TYRE),
    ]


U3 = np.array([S["U"][0], 0, S["U"][1]])
K3 = np.array([S["K"][0], 0, S["K"][1]])
C3 = np.array([S["C"][0], 0, S["C"][1]])
W3 = np.array([S["W"][0], 0, S["W"][1]])
link_done = [(T("link_l"), LEG), (T("washer_u_l"), WASH), (T("pin_u_l"), RED)]
LEGV = (20, 140)


def panels():
    out = []
    # 1 Motor rear screws are accessible only at the open split face.
    gap = np.array([0, -27.0, 0])
    sc, tops = screws("J3507 back", gap)
    out.append(
        dict(
            title="从底盘内侧固定髋电机",
            view=(-16, -56),
            objs=[(T("chassis_l"), GREY), (T("j3507_l", (0, 24, 0)), NEW), (sc, RED)],
            lines=[(t + gap, t) for t in tops],
            labels=[
                ("M3×8 沉头 · 每侧 4 颗", tops[1] + gap, (0.32, 0.91), TXT_RED),
                ("J3507", (16, 55, 11), (0.84, 0.76), TXT),
                ("8P 和 3P 出线口", (0, 6, -26), (0.28, 0.12), TXT),
            ],
            note="插口朝下装入电机，将 8P 和 3P 线从下方窗口引出。\n"
                 "从底盘内侧向外拧入电机后端，每侧 4 颗，共 8 颗。\n确认螺丝头沉入、线束避开接合面，再合拢。",
        )
    )
    # 2 Join the two halves with the socket-head screws.
    gap = np.array([0, 38.0, 0])
    sc, tops = screws("chassis M3x10", gap)
    out.append(dict(title="合拢底盘", objs=base([(sc, RED)]), view=(7, 105),
                    lines=[(t + gap, t) for t in tops],
                    labels=[("5 颗 M3×10 圆柱头", tops[3] + gap, (0.25, 0.90), TXT_RED),
                            ("髋电机输出盘朝外", (0, 40.9, 0), (0.27, 0.18), TXT)],
                    note="把 5 颗 M3 六角螺母嵌入右半底盘的槽内。\n两半对齐后，从左侧穿入 5 颗圆柱头螺丝，交替拧紧。"))
    # 3 IMU, right chassis half and right motor left out so the shelf is visible
    dz = np.array([0, 0, -18.0])
    sc, tops = screws("IMU", dz)
    out.append(
        dict(
            title="IMU 装到隔板上",
            view=(-20, -42),
            objs=[
                (T("chassis_l"), GREY),
                (T("j3507_l"), DARK),
                (T("imu_dm_l1"), NEW),
                (T("usb_c_imu_plug"), BLUE),
                (sc, RED),
            ],
            lines=[(t + (0, 0, 4), t + dz) for t in tops],
            labels=[
                ("IMU（橙色）：带孔的一面朝下\n放在隔板上面", (-3, -18, -42), (0.72, 0.93), TXT),
                ("USB-C 口朝前\n线先插好", (30, -6, -41), (0.14, 0.62), TXT),
                ("4 颗 M2.5×6 盘头\n从隔板下面往上拧", tops[0] + dz, (0.78, 0.10), TXT_RED),
                ("隔板", (20, 12, -50), (0.14, 0.20), TXT),
            ],
            note="图中隐藏右半边底盘，安装时无需拆开。\n螺丝穿过隔板，拧进 IMU 壳体自带的螺纹。",
        )
    )
    # 4 link on the U boss
    d1, d2, d3 = np.array([0, 18, 0.0]), np.array([0, 32, 0.0]), np.array([0, 48, 0.0])
    out.append(
        dict(
            title="连杆装到凸台",
            view=LEGV,
            objs=base([(T("link_l", d1), NEW), (T("washer_u_l", d2), WASH), (T("pin_u_l", d3), RED)]),
            lines=[(U3 + (0, 42.5, 0), U3 + (0, 53.5, 0) + d3)],
            labels=[
                ("台阶螺丝 D4×8", U3 + (0, 53.5, 0) + d3, (0.13, 0.78), TXT_RED),
                ("M4 尼龙垫片", U3 + (0, 50, -4.5) + d2, (0.13, 0.38), TXT),
                ("连杆：空孔这头套凸台", U3 + (-5, 49, 0) + d1, (0.22, 0.94), TXT),
                ("有铜螺母这头朝后\n铜螺母面朝外", C3 + (0, 49, 0) + d1, (0.86, 0.34), TXT),
                ("凸台端面的铜螺母", U3 + (0, 42.5, 0), (0.80, 0.94), TXT),
            ],
            note="先用 4.1 mm 钻头把连杆的空孔铰一遍。\n顺序：台阶螺丝 → 垫片 → 连杆 → 凸台。\n"
                 "拧紧后连杆应能自由转动。",
        )
    )
    # 5 thigh
    d1, d2 = np.array([0, 20, 0.0]), np.array([0, 46, 0.0])
    sc, tops = screws("thigh to J3507", d2)
    out.append(dict(title="大腿装到髋电机输出盘", view=LEGV,
                    objs=base(link_done + [(T("thigh_l", d1), NEW), (sc, RED)]),
                    lines=[(t, t + d2) for t in tops],
                    labels=[("6 颗 M3×8 圆柱头", tops[1] + d2, (0.15, 0.90), TXT_RED),
                            ("大腿（橙色）\n沉孔面朝外", (0, 49, 12) + d1, (0.14, 0.14), TXT),
                            ("细的一头（有铜螺母）朝后", K3 + (0, 49, 0) + d1, (0.74, 0.10), TXT)],
                    note="6 颗 M3×8 圆柱头穿过大腿的沉孔，拧进电机输出盘。\n先按第 04 步装好连杆，再装大腿。"))
    # 6 wheel motor into the calf, seen from the inside
    d1, d2 = np.array([0, 22, 0.0]), np.array([0, -24, 0.0])
    sc, tops = screws("calf to H3510", d2)
    out.append(dict(title="轮电机装进小腿（桌上装，从内侧看）", view=(20, -140),
                    objs=[(T("calf_l"), NEW), (T("h3510_stator_l", d1), DARK), (T("h3510_rotor_l", d1), DARK),
                          (T("h3510_plug_l", d1), BLUE), (sc, RED)],
                    lines=[(t + d1 + (0, 8, 0), t + d2) for t in tops],
                    labels=[("4 颗 M3×10 圆柱头\n从小腿内侧拧", tops[2] + d2, (0.81, 0.45), TXT_RED),
                            ("轮电机 H3510", W3 + (-12, 80, -12) + d1, (0.16, 0.08), TXT),
                            ("接口（蓝色）\n朝膝盖方向", (-13, 60, -82) + d1, (0.13, 0.50), TXT),
                            ("上孔：接连杆", C3 + (0, 49.3, 0), (0.62, 0.93), TXT),
                            ("下孔：膝盖，接大腿", K3 + (0, 49.3, 0), (0.70, 0.74), TXT),
                            ("小腿（橙色）", (-30, 49.3, -60), (0.74, 0.61), TXT)],
                    note="电机固定面的圆台阶对准小腿上的圆槽，接口朝膝盖。\n4 颗 M3×10 从小腿内侧的沉孔拧进电机。"))
    # 7 hub + tyre
    d1, d2, d3 = np.array([0, 24, 0.0]), np.array([0, 50, 0.0]), np.array([0, 24, 0.0])
    sc, tops = screws("hub to rotor", d2)
    out.append(
        dict(
            title="轮毂和轮胎",
            view=(20, 140),
            objs=[
                (T("calf_l"), LEG),
                (T("h3510_stator_l"), DARK),
                (T("h3510_rotor_l"), DARK),
                (T("h3510_plug_l"), BLUE),
                (T("hub_l", d1), NEW),
                (T("tyre_l", d3), TYRE),
                (sc, RED),
            ],
            lines=[(t, t + d2) for t in tops],
            labels=[
                ("6 颗 M3×8 沉头", tops[1] + d2, (0.15, 0.62), TXT_RED),
                ("轮毂（橙色）", W3 + (0, 92.5, -10) + d1, (0.16, 0.06), TXT),
                ("轮胎（TPU）", W3 + (-20, 80, -26) + d3, (0.52, 0.04), TXT),
                ("电机转子", W3 + (-10, 80, 19), (0.84, 0.22), TXT),
            ],
            note="轮毂杯口套住电机转子，6 颗 M3×8 沉头拧进转子端面。\n轮胎用热水泡软后撑到轮毂上，靠住外侧挡边。",
        )
    )
    # 8 wheel module onto K and C
    d1, d2 = np.array([0, 30, 0.0]), np.array([0, 62, 0.0])
    sc_t, _ = screws("thigh to J3507")
    out.append(
        dict(
            title="轮子模块装到大腿和连杆",
            view=LEGV,
            objs=base(
                link_done
                + [(T("thigh_l"), LEG), (sc_t, RED)]
                + wheel(d1, new=True)
                + [(T("pin_k_l", d2), RED), (T("pin_c_l", d2), RED)]
            ),
            lines=[(K3 + (0, 49, 0), K3 + (0, 60, 0) + d2), (C3 + (0, 49, 0), C3 + (0, 60, 0) + d2)],
            labels=[
                ("台阶螺丝 D4×8 ×2\n这里不加垫片", C3 + (0, 60, 0) + d2, (0.15, 0.90), TXT_RED),
                ("", K3 + (0, 60, 0) + d2, (0.15, 0.90), TXT_RED),
                ("上孔 → 连杆的铜螺母", C3 + (0, 49, 0), (0.78, 0.95), TXT),
                ("下孔 → 大腿的铜螺母", K3 + (0, 49, 0), (0.84, 0.50), TXT),
                ("小腿（橙色）", (-45, 56.7, -50) + d1, (0.84, 0.20), TXT),
            ],
            note="先用 4.1 mm 钻头把小腿上端的两个孔铰一遍。\n台阶螺丝穿过小腿，分别拧进大腿和连杆里的铜螺母。",
        )
    )
    # 9 Connector envelopes follow the wiring diagrams.
    stacks = []
    for side in (1, -1):
        for layer in (0, 1):
            pcb, xt, cable = board(side, layer)
            stacks.extend([(box(*pcb), PCB if layer else LEG), (box(*xt), WASH), (box(*cable), TYRE)])
    out.append(
        dict(
            title="安装四块电机转接板",
            view=(56, 145),
            objs=base(stacks),
            frame=[(x, y, z) for x in (-55, 42) for y in (-34, 34) for z in (10, 65)],
            labels=[
                ("左侧 XT30 朝后", (-37, 15, 45), (0.86, 0.28), TXT),
                ("右侧 XT30 朝前", (23, -18, 41), (0.22, 0.87), TXT),
            ],
            note="按小车前进方向分左右，桅杆两侧各叠两块转接板。\n"
                 "每台电机的 8P 和 3P 接到同一块板，内外层按线长安排。\n一分四供电线的四个 XT30 分支可互换。",
        )
    )
    # 10 Look up from the battery side. BUCK is a visual envelope.
    buck = box(*BUCK)
    out.append(
        dict(
            title="先装托板底面的两块板",
            view=(-65, 173),
            objs=[(T("head_tray"), GREY), (T("usb_can"), BLUE), (buck, NEW)],
            labels=[
                ("左后 · 小降压板", buck.mean(axis=(0, 1)), (0.22, 0.84), TXT),
                ("右侧 · USB2CAN", (-10, -32, 62), (0.78, 0.16), TXT),
            ],
            note="从电池侧向上看。降压板横放，4R7 电感朝下。\n先固定两块板并接好线，避开桅杆和螺孔。\n"
                 "橙色块只标示降压板的位置。",
        )
    )
    # 11 Tray and K1
    d1, d2, d3, d4 = np.array([0, 0, 24.0]), np.array([0, 0, 44.0]), np.array([0, 0, 64.0]), np.array([0, 0, 88.0])
    sc1, t1 = screws("tray to mast", d2)
    sc2, t2 = screws("K1 M2.5", d4)
    out.append(
        dict(
            title="托板和 K1",
            view=(24, 140),
            objs=base(
                [
                    (T("head_tray", d1), NEW),
                    (T("usb_can", d1), BLUE),
                    (buck + d1, DARK),
                    (sc1, RED),
                    (T("k1_muse_pi_pro", d3), PCB),
                    (sc2, RED),
                ]
            ),
            frame=[(x, y, z) for x in (-46, 31) for y in (-53, 51) for z in (30, 190)],
            lines=[(t - (0, 0, 3), t + d2) for t in t1] + [(t - (0, 0, 2) + d1, t + d4) for t in t2],
            labels=[
                ("4 颗 M2.5×6 盘头", t2[1] + d4, (0.14, 0.94), TXT_RED),
                ("K1（绿色）\nUSB 口朝左", (-7, 45, 85) + d3, (0.10, 0.62), TXT),
                ("4 颗 M3×8 沉头\n拧进桅杆顶的铜螺母", t1[2] + d2, (0.86, 0.14), TXT_RED),
                ("托板（橙色）", (25, 28, 71) + d1, (0.11, 0.28), TXT),
                ("桅杆顶", (-7, 0, 68), (0.14, 0.08), TXT),
            ],
            note="先用 4 颗 M3×8 沉头螺丝把托板固定在桅杆上。\n再放 K1，USB 口朝左，用 4 颗 M2.5×6 盘头螺丝固定。",
        )
    )
    # 12 finished skeleton
    full = base(
        stacks
        + [(buck, DARK)]
        + link_done
        + [(T("thigh_l"), LEG)]
        + wheel((0, 0, 0))
        + [(T("pin_k_l"), RED), (T("pin_c_l"), RED)]
    )
    for n, c in (
        ("link_r", LEG),
        ("washer_u_r", WASH),
        ("pin_u_r", RED),
        ("thigh_r", LEG),
        ("calf_r", LEG),
        ("h3510_stator_r", DARK),
        ("h3510_rotor_r", DARK),
        ("hub_r", LEG),
        ("tyre_r", TYRE),
        ("pin_k_r", RED),
        ("pin_c_r", RED),
        ("head_tray", LEG),
        ("usb_can", BLUE),
        ("k1_muse_pi_pro", PCB),
        ("battery_6s850", BATT),
        ("battery_strap", TYRE),
        ("imu_dm_l1", DARK),
    ):
        full.append((T(n), c))
    out.append(
        dict(
            title="骨架完成",
            view=(18, 150),
            objs=full,
            labels=[
                ("电池（蓝色）：放进后面的\n电池仓，绑带扎紧", (-61, 0, 5), (0.82, 0.62), TXT),
                ("K1", (-30, 0, 95), (0.84, 0.94), TXT),
            ],
            note="电池绑紧，保持电池 XT30 断开。核对供电与 CAN 走线。\n合壳前手动检查双腿全行程，避免拉线、夹线。\n"
                 "后壳开口应能直接拔插电池 XT30。",
        )
    )
    return out


def run(i):
    p = panels()[i]
    img, ext, (R, U) = render(p["objs"], *p["view"], frame=p.get("frame"))
    return i, img, ext, R, U


if __name__ == "__main__":
    PS = panels()
    only = [int(a) - 1 for a in sys.argv[1:]] or list(range(len(PS)))
    with Pool(min(9, len(only))) as pool:
        res = {i: r for i, *r in pool.map(run, only)}
    cols = 3 if len(only) > 1 else 1
    rows = math.ceil(len(only) / cols)
    HF = 8.6 * rows + 1.0
    fig = plt.figure(figsize=(7.0 * cols, HF))
    gs = fig.add_gridspec(
        rows, cols, left=0.012, right=0.988, top=1 - 1.15 / HF, bottom=1.05 / HF, wspace=0.05, hspace=0.24
    )
    fig.suptitle("小鸡骨架安装流程      全程断开电池 XT30      红色为螺丝      两侧腿部镜像安装", fontsize=19,
                 y=1 - 0.30 / HF)
    for k, i in enumerate(only):
        p = PS[i]
        img, ext, R, U = res[i]
        ax = fig.add_subplot(gs[k // cols, k % cols])
        ax.imshow(img, extent=ext, interpolation="lanczos")
        ax.set_aspect("equal")
        ax.set_xticks([])
        ax.set_yticks([])
        for sp in ax.spines.values():
            sp.set_color("#bbbbbb")
        def pr(q):
            return (float(np.dot(q, R)), float(np.dot(q, U)))
        for a, b in p.get("lines", []):
            (xa, ya), (xb, yb) = pr(np.asarray(a, float)), pr(np.asarray(b, float))
            ax.plot([xa, xb], [ya, yb], color=TXT_RED, lw=0.9, ls=(0, (4, 3)), zorder=5)
        for text, pt, (fx, fy), col in p["labels"]:
            q = pr(np.asarray(pt, float))
            ax.annotate(
                text or " ",
                q,
                (fx, fy),
                textcoords="axes fraction",
                color=col,
                fontsize=13,
                ha="center",
                va="center",
                zorder=12,
                arrowprops=dict(arrowstyle="-|>", color=col, lw=1.3, shrinkA=2, shrinkB=1, mutation_scale=11),
                bbox=dict(fc="white", ec=col, lw=0.8, alpha=0.95 if text else 0.0, boxstyle="round,pad=0.3"),
            )
        ax.set_title(f"{i+1:02d}   {p['title']}", fontsize=16, pad=7, loc="left", fontweight="bold")
        ax.text(
            0.0,
            -0.02,
            p["note"],
            transform=ax.transAxes,
            fontsize=13,
            va="top",
            ha="left",
            linespacing=1.45,
            color="#333333",
        )
    os.makedirs("out", exist_ok=True)
    name = "out/assembly.png" if len(only) == len(PS) else "out/assembly_part.png"
    fig.savefig(name, dpi=80)
    print("ok", name)
