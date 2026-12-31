"""Exploded-view HTML (self-contained, three.js r169 inlined): build/chick_explode.html
Run with the venv python after cad_build (needs build/stl + build/manifest.json)."""
import base64
import json
import math
import os
import numpy as np
import trimesh
from trimesh.graph import smooth_shade
ROOT = os.environ.get("CHICK_ROOT", os.getcwd())
def B(p):
    return os.path.join(ROOT, p)
man = json.load(open(B("build/manifest.json")))

ZH = [  # prefix, Chinese name, group
    ("shell_upper", "头盖", "shell"),
    ("shell_lower", "身体", "shell"),
    ("wing", "翅膀", "shell"),
    ("tuft", "呆毛", "shell"),
    ("beak", "嘴", "shell"),
    ("tail_hatch", "尾门（带尾巴）", "shell"),
    ("magnet", "磁铁 6x3", "shell"),
    ("steel_disc", "铁片 D6x0.5（粘在尾门内侧）", "shell"),
    ("eye_holder", "眼睛支架", "shell"),
    ("eye_lcd", "眼睛圆屏（占位）", "elec"),
    ("camera", "摄像头（占位）", "elec"),
    ("power_button", "电源按钮 D8", "elec"),
    ("head_tray", "K1 托板", "head"),
    ("k1_muse_pi_pro", "K1 主板 MUSE Pi Pro（占位）", "head"),
    ("chassis", "底盘半边", "chassis"),
    ("pocket", "侧挡板", "chassis"),
    ("j3507_plug", "J3507 插头（占位）", "motor"),
    ("j3507", "髋电机 DM-J3507", "motor"),
    ("h3510_plug", "H3510 插头（占位）", "motor"),
    ("h3510_stator", "轮电机 H3510 固定部分", "motor"),
    ("h3510_rotor", "轮电机 H3510 转子", "motor"),
    ("battery", "电池 6S 850", "elec"),
    ("battery_strap", "电池魔术贴绑带 15 mm", "elec"),
    ("imu_dm_l1", "IMU 达妙 DM-IMU-L1", "elec"),
    ("usb_c_imu_plug", "IMU 的 USB-C 插头（占位）", "elec"),
    ("usb_can", "达妙 USB2CAN（贴在托板下面）", "elec"),
    ("buck_switch", "降压 + MOS 开关块（占位）", "elec"),
    ("speaker", "喇叭 + 麦克风", "elec"),
    ("thigh", "大腿", "leg"),
    ("link", "连杆", "leg"),
    ("calf", "小腿", "leg"),
    ("pin_u", "U 轴台阶螺丝 D4x8", "screw"),
    ("pin_k", "K 轴台阶螺丝 D4x8", "screw"),
    ("pin_c", "C 轴台阶螺丝 D4x8", "screw"),
    ("washer_u", "M4 尼龙垫片 1.5", "screw"),
    ("hub", "轮毂", "leg"),
    ("tyre", "轮胎 TPU", "leg"),
]
OFF = [  # prefix -> explode offset for the left / centre part (right parts: y mirrored)
    ("shell_upper", (0, 0, 175)),
    ("magnet_head", (0, 0, 175)),
    ("tuft", (0, 0, 175)),
    ("k1_muse_pi_pro", (0, 0, 130)),
    ("head_tray", (0, 0, 90)),
    ("magnet_post", (0, 0, 90)),
    ("shell_lower", (0, 0, -200)),
    ("power_button", (0, 0, -225)),
    ("eye_holder", (0, 0, -200)),
    ("eye_lcd", (0, 0, -200)),
    ("beak", (25, 0, -200)),
    ("camera", (10, 0, -200)),
    ("tail_hatch", (-45, 0, -200)),
    ("steel_disc_hatch", (-45, 0, -200)),
    ("magnet_hatch", (0, 0, -200)),
    ("chassis", (0, 15, 0)),
    ("j3507", (0, 45, 0)),
    ("speaker", (0, 15, -30)),
    ("imu_dm_l1", (0, 0, -45)),
    ("usb_c_imu_plug", (30, 0, -45)),
    ("usb_can", (0, 0, 90)),
    ("battery", (0, 0, 50)),
    ("battery_strap", (0, 0, 50)),
    ("buck_switch", (45, 0, 0)),
    ("pocket", (0, 60, 0)),
    ("thigh", (0, 65, 0)),
    ("link", (0, 80, 0)),
    ("pin_u", (0, 95, 0)),
    ("washer_u", (0, 93, 0)),
    ("calf", (0, 100, 0)),
    ("h3510", (0, 100, 0)),
    ("pin_k", (0, 115, 0)),
    ("pin_c", (0, 115, 0)),
    ("hub", (0, 120, 0)),
    ("tyre", (0, 140, 0)),
    ("wing", (0, 180, 30)),
]
GROUPS = [("shell", "外壳（头盖 / 身体 / 翅膀）"), ("head", "K1 和托板"), ("chassis", "底盘 / 侧挡板"),
          ("motor", "电机"), ("elec", "电子件 / 电池"), ("leg", "腿 / 轮子"), ("screw", "螺丝 / 螺母 / 台阶螺丝")]


def lookup(table, name):
    best = None
    for row in table:
        if name.startswith(row[0]) and (best is None or len(row[0]) > len(best[0])):
            best = row
    return best


def side(name):
    return -1.0 if name.endswith("_r") or "_r_" in name else 1.0


def offset(name):
    o = lookup(OFF, name)[1]
    return [o[0], o[1] * side(name), o[2]]


def b64(a):
    return base64.b64encode(np.ascontiguousarray(a).tobytes()).decode()


parts = []
for p in man["parts"]:
    m = trimesh.load(B("build/stl/%s.stl" % p["name"]))
    m.merge_vertices()
    s = smooth_shade(m, angle=math.radians(35))
    v = np.round(np.asarray(s.vertices) * 100).astype(np.int16)
    f = np.asarray(s.faces)
    big = len(v) > 65535
    zh, grp = lookup(ZH, p["name"])[1:] if lookup(ZH, p["name"]) else (p["name"], "elec")
    parts.append(dict(name=p["name"], zh=zh, group=grp, color=p["color"], kind=p["kind"], mat=p["material"],
                      mass=p["mass_g"], off=offset(p["name"]), pos=b64(v),
                      idx=b64(f.astype(np.uint32 if big else np.uint16)), i32=big))

ZHF = {"wing M3x8 csk": "翅膀 M3x8 沉头", "J3507 back M3x8 csk": "J3507 后端面 M3x8 沉头",
       "chassis M3x10 socket + hex nut": "底盘两半 M3x10 + 螺母", "body to keel M3x8 csk": "底壳到龙骨 M3x8 沉头",
       "tray to mast M3x8 csk": "托板到桅杆 M3x8 沉头", "IMU M2.5x6 pan": "IMU M2.5x6 盘头",
       "K1 M2.5x6 pan": "K1 M2.5x6 盘头", "thigh to J3507 M3x8 socket": "大腿到 J3507 M3x8",
       "calf to H3510 M3x10 socket": "小腿到 H3510 M3x10", "hub to rotor M3x8 csk": "轮毂到转子 M3x8 沉头"}
MIRROR_STEPS = {"chassis halves", "legs", "wheel module", "wings"}
fasts, nuts = [], []
for f in man["fasteners"]:
    if f["kind"] == "shoulder":
        continue                       # modelled as parts (pin_*)
    copies = [1.0, -1.0] if f["step"] in MIRROR_STEPS else [1.0]
    for sg in copies:
        top = [f["top"][0], f["top"][1] * sg, f["top"][2]]
        ax = [f["axis"][0], f["axis"][1] * sg, f["axis"][2]]
        host = f["through"][0]
        if sg < 0:
            host = host[:-2] + "_r" if host.endswith("_l") else host
        o = offset(host)
        o = [o[i] - 20.0 * ax[i] for i in range(3)]
        fasts.append(dict(name=ZHF.get(f["name"], f["name"]), kind=f["kind"], d=f["d"], L=f["L"], top=top, axis=ax,
                          head=f["head"], off=o, engage=f["engage"], left=f["depth_left"], qty=f["qty"]))
        if "nut" in f["name"]:
            if f["name"].startswith("chassis"):
                dist, t, af = 9.41, 2.4, 5.5
            else:
                dist, t, af = 10.1, 1.6, 4.0
            onut = offset("chassis_r") if f["name"].startswith("chassis") else offset("imu_dm_l1")
            onut = [onut[i] + 15.0 * ax[i] for i in range(3)]
            nuts.append(dict(name="M%d 螺母" % round(f["d"]), c=[top[i] + ax[i] * (dist + t / 2) for i in range(3)],
                             axis=ax, t=t, af=af, off=onut))

data = dict(parts=parts, fasteners=fasts, nuts=nuts, groups=GROUPS, ground_z=man["ground_z"])
V3 = B("hardware/cad/vendor/three-r169")
three = base64.b64encode(open(os.path.join(V3, "three.module.js"), "rb").read()).decode()
orbit = base64.b64encode(open(os.path.join(V3, "OrbitControls.js"), "rb").read()).decode()
html = open(B("hardware/cad/explode_template.html")).read()
html = (
    html.replace("__THREE__", three)
    .replace("__ORBIT__", orbit)
    .replace("__DATA__", json.dumps(data, ensure_ascii=False, separators=(",", ":")))
)
open(B("build/chick_explode.html"), "w").write(html)
print("parts %d, screws %d, nuts %d, html %.1f MB" % (len(parts), len(fasts), len(nuts), len(html) / 1e6))
