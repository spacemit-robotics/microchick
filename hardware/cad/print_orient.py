"""How each printed part goes on the bed: robot-frame 'down' vector of the left / centre part (right parts mirror y),
the bed text, the support zones and a note. A zone is (label, robot box x0 x1 y0 y1 z0 z1 of the left part, kind):
kind "support" = tree supports there, "bridge" = printed as a bridge, no supports.
hardware/cad/print_check.py requires every overhang / island / bridge it finds to lie in a listed zone;
hardware/cad/package.py prints the zone labels as the support column. Shared by both."""
import math
import params as P


def _egg_normal(y, z):
    cx, cy, cz = P.EGG_C
    ax, ay, az = P.EGG_R
    x = cx + ax * math.sqrt(1 - ((y - cy) / ay) ** 2 - ((z - cz) / az) ** 2)
    n = ((x - cx) / ax ** 2, (y - cy) / ay ** 2, (z - cz) / az ** 2)
    k = math.sqrt(sum(v * v for v in n))
    return tuple(v / k for v in n)


_eye = _egg_normal(39.0, 62.0)
_beak = (1.0, 0.0, -0.2)
_bk = math.sqrt(sum(v * v for v in _beak))
ALL = (-200, 200, -200, 200, -200, 200)

def _mirror(b):
    return (b[0], b[1], -b[3], -b[2], b[4], b[5])


CHASSIS = [("U 轴臂外端下", (-37, -18, 24, 28, 16, 46), "support"),
           ("隔板吊架下", (-15, 15, 21, 23, -48, -23), "support"),
           ("套筒下窗口上沿", (-12, 12, 13, 15, -29, -18), "support"),
           ("电池绑带槽外梁（16 mm）", (-55, -37, 25, 26.5, -45, -40), "bridge")]
ORIENT = {  # prefix: (down vector, bed face, zones, note)
    "shell_upper": (
        (0, 0, -1),
        "头盖：开口朝下放床上，圆顶朝上",
        # one zone per cap seat, at the head-tray posts (TRAY_POSTS in cad_build.py)
        [
            ("4 个磁铁座底下", (-48.5, -34.5, 31, 45, 94, 106), "support"),
            ("4 个磁铁座底下", (19.6, 33.6, 21, 35, 94, 106), "support"),
            ("4 个磁铁座底下", (-37, -23, -55.6, -41.6, 94, 106), "support"),
            ("4 个磁铁座底下", (-10, 4, -55.6, -41.6, 94, 106), "support"),
            ("顶部内侧", (-50, 20, -35, 35, 118, 131), "support"),
        ],
        "",
    ),
    "shell_lower": (
        (0, 0, 1),
        "身体：开口（搭接唇）朝下放床上，底朝上",
        [
            ("唇外一圈台阶下", (-82, 52, -67, 67, 87.5, 90.5), "support"),
            ("肚子内底", (-50, 20, -38, 38, -80, -64), "support"),
            ("尾门台阶和开口下沿", (-90, -78, -19, 19, -32, -18), "support"),
            ("6 个翅膀凸台根部", (-50, 10, 66, 90, 30, 75), "support"),
            ("6 个翅膀凸台根部", (-50, 10, -90, -66, 30, 75), "support"),
            # eye hole lower rim = the roof of the hole in print; its last layer closes a gap of a few mm
            # Allow for variation in the tessellated rim.
            ("两个眼睛孔下沿（打印时在顶上，最后一两层合拢）", (48, 60, 32, 47, 44, 48), "bridge"),
            ("两个眼睛孔下沿（打印时在顶上，最后一两层合拢）", (48, 60, -47, -32, 44, 48), "bridge"),
        ],
        "外圈 brim 8 mm；龙骨 4 个螺丝孔周围的支撑痕刮平（龙骨凸台贴在那里）",
    ),
    "wing": (
        (0, 1, 0),
        "外侧（羽面）朝下，柱子朝上",
        [("羽面（外表面）", ALL, "support")],
        "brim 5 mm；羽面是曲面，平放只有中间不到 180 mm² 贴床，支撑点在外表面，打完磨平",
    ),
    "tuft": ((1, 0, 0), "前面朝下平放", [("贴床面四周曲面离床处", ALL, "support")], "brim 3 mm"),
    "beak": (tuple(-v / _bk for v in _beak), "插头端放床上", [("嘴下沿", (63, 68, -10, 10, 38, 46), "support")], ""),
    "tail_hatch": (
        (0, 0, -1),
        "下沿朝下立着打，尾巴朝外",
        [("上沿挂钩下", (-96, -88, -12, 12, 4, 14), "support"), ("尾巴下面", (-110, -88, -6, 6, -16, -8), "support")],
        "brim 5 mm",
    ),
    "chassis_l": ((0, -1, 0), "合缝面（两半对接的大平面）放床上", CHASSIS, "螺母槽开口朝上，不要支撑"),
    "chassis_r": (
        (0, 1, 0),
        "合缝面（两半对接的大平面）放床上",
        [(lab, _mirror(b), k) for lab, b, k in CHASSIS],
        "螺母槽开口朝上，不要支撑",
    ),
    "head_tray": ((0, 0, -1), "平面朝下，柱子朝上", [], ""),
    "pocket": ((0, -1, 0), "平放", [], ""),
    "eye_holder": (tuple(-v for v in _eye), "背板放床上", [], ""),
    "thigh": ((0, 1, 0), "外侧（沉孔面）放床上，轮毂朝上", [], "切片打开沉孔桥接（部分桥接），沉孔台阶是螺丝头压的面"),
    "link": ((0, 1, 0), "平放", [], ""),
    "calf": ((0, -1, 0), "内侧（沉孔面）放床上，垫台朝上", [], "切片打开沉孔桥接（部分桥接），沉孔台阶是螺丝头压的面"),
    "hub": ((0, 1, 0), "面板（沉头孔面）放床上，杯口朝上", [], "内侧挡边 1.3 mm 悬垂可直接打"),
    "tyre": ((0, 1, 0), "平放", [], ""),
}


# slicer walls / infill per part (cad_build's mass model uses the matching fill share); 0.4 nozzle, 0.2 layers
_LOOK = "3 圈墙 20% gyroid"
FILL = {"shell": _LOOK + "（壳 1.8 mm 等于实心）", "wing": _LOOK, "tuft": _LOOK, "beak": _LOOK, "tail_hatch": _LOOK,
        "eye_holder": _LOOK, "pocket": _LOOK, "head_tray": _LOOK,
        "chassis": "4 圈墙 40% gyroid",
        "thigh": "100% 填充", "link": "100% 填充", "calf": "100% 填充",
        "hub": "4 圈墙 50% gyroid",
        "tyre": "慢速 25 mm/s，3 圈墙 30% gyroid",
        "coupon": "4 圈墙 40% gyroid，和底盘一样"}


def fill(name):
    return FILL[max((k for k in FILL if name.startswith(k)), key=len)]   # no match -> ValueError: every part needs one


def support_text(zones, note):
    sup = list(dict.fromkeys(z[0] for z in zones if z[2] == "support"))
    bri = list(dict.fromkeys(z[0] for z in zones if z[2] == "bridge"))
    parts = []
    if sup:
        parts.append("树状支撑：" + "、".join(sup))
    if bri:
        parts.append("按桥打、不加支撑：" + "、".join(bri))
    if not parts:
        parts.append("无")
    return "；".join(parts + ([note] if note else []))


def lookup(name):
    key = max((k for k in ORIENT if name.startswith(k)), key=len)
    d, bed, zones, note = ORIENT[key]
    mirror = (name.endswith("_r") or "_r_" in name) and not key.endswith("_r")
    if mirror:
        d = (d[0], -d[1], d[2])
        zones = [(lab, _mirror(b), kind) for lab, b, kind in zones]
    return key, d, bed, support_text(zones, note), zones
