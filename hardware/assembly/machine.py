"""Combine the installed robot meshes with the hardware and wiring for the offline guide.

All points and vectors are in the hip frame, in mm. Entry vectors describe
illustrative moves. Screw axes and lengths come from the mounting geometry.
"""

from collections import Counter

import numpy as np

from hardware.wiring.adapters import BUCK, board
from hardware.wiring.body_route import hip_route
from hardware.wiring.leg_route import R, side_route
from hardware.wiring.wlib import MAN, S0, P

# Only the fastener patterns shared by both skeletons belong to this assembly.
# Map the first through part to its step, title, and whether to mirror in y.
PATTERNS = {
    ("chassis halves", "chassis_l"): (2, "髋电机后端", True),
    ("join halves", "chassis_l"): (3, "底盘合拢", False),
    ("chassis fit-out", "chassis_l"): (4, "IMU", False),
    ("chassis fit-out", "chassis_r"): (4, "IMU", False),
    ("legs", "thigh_l"): (6, "大腿固定", True),
    ("wheel module", "calf_l"): (7, "轮电机固定", True),
    ("wheel module", "hub_l"): (8, "轮毂固定", True),
    ("head tray", "head_tray"): (12, "托板", False),
    ("K1", "k1_muse_pi_pro"): (13, "K1", False),
}
HEADS = {"csk": "沉头", "socket": "圆柱头", "pan": "盘头"}


def hardware():
    items = []
    counts = Counter()
    for f in MAN["fasteners"]:
        key = (f["step"], f["through"][0])
        if key not in PATTERNS or f["kind"] == "shoulder":
            continue
        step, title, mirror = PATTERNS[key]
        for sign in (1, -1) if mirror else (1,):
            pos, axis = (np.array(f[k]) * [1, sign, 1] for k in ("top", "axis"))
            kind, d, length = f["kind"], f["d"], f["L"]
            counts[kind, d, length] += 1
            items.append(
                {
                    "step": step,
                    "name": f"{title} · M{d:g}×{length:g} {HEADS[kind]}",
                    "kind": kind,
                    "d": d,
                    "length": length,
                    "head": f["head"],
                    "pos": pos.tolist(),
                    "axis": axis.tolist(),
                }
            )
            if step == 3:
                items.append(
                    {
                        "step": 3,
                        "name": "底盘 · M3 六角螺母",
                        "kind": "nut",
                        "pos": (pos + 9.41 * axis).tolist(),
                        "axis": axis.tolist(),
                    }
                )
    expected = {("csk", 3, 8): 24, ("socket", 3, 8): 12, ("socket", 3, 10): 13, ("pan", 2.5, 6): 8}
    if counts != expected or len(items) != 62:
        raise ValueError(f"Check skeleton fasteners against the BOM: {counts}")

    # The four keel and two comb inserts are already included with the shell.
    for sign in (1, -1):
        for x in (-15, 1):
            items.append(
                {
                    "step": 1,
                    "name": "桅杆 · M3×4 铜螺母",
                    "kind": "insert",
                    "pos": [x, sign * 7, 68],
                    "axis": [0, 0, -1],
                }
            )
        for step, pivot, y in ((1, "U", P.Y_UBOSS[1]), (5, "C", P.Y_THIGH[1]), (6, "K", P.Y_THIGH[1])):
            x, z = S0[pivot]
            items.append(
                {
                    "step": step,
                    "name": f"{pivot} 轴 · M3×4 铜螺母",
                    "kind": "insert",
                    "pos": [x, sign * y, z],
                    "axis": [0, -sign, 0],
                }
            )
    return items


def machine(parts, axes):
    meshes = [row for row in parts if not row[0].startswith("detail_")]
    names = {row[0] for row in meshes}
    covers = {"front", "rear", "eye_L", "eye_R", "key_L", "key_R", "beak"}
    if len(names) != 56 or not covers <= names or len(axes) != 6:
        raise ValueError("Check the visible meshes and the six front/rear cover mounts")
    if any(
        name.startswith(("shell_", "wing_", "pocket_", "magnet_", "tail_hatch", "buck_switch_xt30"))
        for name in names
    ):
        raise ValueError("Unexpected housing geometry")
    boards = [
        {"sign": sign, "layer": layer, "boxes": board(sign, layer)} for sign in (1, -1) for layer in (0, 1)
    ]
    wires = []
    for side in ("left", "right"):
        segments = list(side_route(S0, side))
        path = np.concatenate([a if i == 0 else a[1:] for i, (_, a) in enumerate(segments)])
        if not np.isfinite(path).all():
            raise ValueError(f"Invalid cable path: {side}")
        wires.append(path.round(4).tolist())
    return {
        "meshes": meshes, "axes": axes, "hardware": hardware(),
        "boards": boards, "buck": BUCK, "wires": wires, "cableRadius": R,
        "hips": {side: hip_route(side).tolist() for side in ("left", "right")},
    }
