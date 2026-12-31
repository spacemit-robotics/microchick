"""Export a print batch: the chosen parts as STLs already turned into the print orientation of
hardware/cad/print_orient.py (bed face at z = 0, long side along x, unit mm), a Chinese sheet (README.md) and a zip.
Every part must exist, have an orientation and a fill entry, and keep its volume; the bed face of each turned STL
is compared with print_check's contact (mean area of its first two voxel layers) at the same layer heights.
Run: venv python hardware/cad/batch.py <dir> <title> <part,part,...>  ->  hardware/batches/<dir>/ +
hardware/batches/<dir>.zip"""

import json
import os
import shutil
import sys
import zipfile
import numpy as np
import trimesh
import print_orient as PO
from print_check import rot_down

NAMES = {
    "chassis": "底盘",
    "head_tray": "头部托板（装 K1）",
    "thigh": "大腿",
    "link": "连杆",
    "calf": "小腿",
    "hub": "轮毂",
    "tyre": "轮胎",
    "shell_upper": "头盖",
    "shell_lower": "身体",
    "wing": "翅膀",
    "tuft": "头顶毛",
    "beak": "嘴",
    "tail_hatch": "尾门",
    "eye_holder": "眼睛支架",
    "pocket": "侧挡板",
    "coupon_holes": "公差试块：孔板",
    "coupon_rings": "公差试块：圆环",
}
COUPON_ZH = {  # no: (English text in build/coupon_map.json must start with this, Chinese)
    "1": ("D4.1 through", "D4.1 通孔：转轴孔，用 4.1 钻头铰过后 D4 台阶螺丝能转、不晃"),
    "2": ("D4.1 x 6.7", "D4.1 深 6.7：M3x4 热熔螺母（龙骨 / 桅杆 / U 凸台的深孔），压到和表面平"),
    "3": ("D4.1 x 5.0", "D4.1 深 5.0：M3x4 热熔螺母（大腿 / 连杆，翼内定位片不装螺母）"),
    "4": ("D2.9 through", "D2.9 通孔：M2.5 螺丝能穿过"),
    "5": ("D3.4 through", "D3.4 通孔：M3 螺丝能穿过"),
    "6": ("M3 countersink", "M3 沉头孔（上口 D6.2）+ D3.4：沉头螺丝头不高出表面"),
    "7": ("D6.2 x 3.2 - 6x3 magnet", "D6.2 深 3.2：磁铁试孔，前后壳无需磁铁，可跳过"),
    "8": ("D2.2 x 6", "D2.2 深 6：M2.5 盘头拧得进、不滑牙（K1 柱子）"),
    "9": ("M3 hex nut trap", "M3 六角螺母槽（对边 5.8 深 2.6）+ D3.4：螺母放进去不转"),
    "10": ("D6.2 x 3.2 counterbore", "D6.2 深 3.2 沉孔 + D3.4：M3 圆柱头螺丝头放得进"),
    "11": ("D8.2 through", "D8.2 通孔：按钮试孔，前后壳无独立按钮孔，可跳过"),
    "A": ("J3507 sleeve bore D46.4", "J3507 套筒孔 D46.4：电机（D46）推得进去、不晃"),
    "B": ("hub cup D43.2", "轮毂杯口 D43.2：套在 H3510 转子（D42）外面转得动"),
    "C": ("calf spigot pocket D20.2", "小腿止口槽 D20.2 深 1.6：H3510 的 D20 止口放得进"),
}


def slicer_supports(zones, note):
    """Support column for the printer: auto tree supports at the same 30 deg limit print_check uses; the zones say
    where they must appear, bridge zones may lose whatever the slicer puts under them."""
    sup = list(dict.fromkeys(z[0] for z in zones if z[2] == "support"))
    bri = list(dict.fromkeys(z[0] for z in zones if z[2] == "bridge"))
    out = ["自动树状支撑（悬垂阈值 30°），主要在：" + "、".join(sup)] if sup else ["关掉支撑"]
    if bri:
        out.append("按桥打：" + "、".join(bri) + "（切片软件在这里加的支撑可以删掉）")
    return "；".join(out + ([note] if note else []))


def zh_name(n):
    key = max((k for k in NAMES if n.startswith(k)), key=len)
    side = "（左）" if n.endswith("_l") else "（右）" if n.endswith("_r") else ""
    return NAMES[key] + side


def turned(name, d, source="build/stl"):
    m = trimesh.load(os.path.join(source, name + ".stl"))
    vol = m.volume
    m.apply_transform(rot_down(d))
    xy = m.convex_hull.vertices[:, :2]
    T2, _ = trimesh.bounds.oriented_bounds_2D(xy)            # long side of the footprint along x
    T = np.eye(4)
    T[:2, :2], T[:2, 3] = T2[:2, :2], T2[:2, 2]
    m.apply_transform(T)
    ext = m.extents
    if ext[1] > ext[0]:
        m.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [0, 0, 1]))
    m.apply_translation([-m.bounds[:, 0].mean(), -m.bounds[:, 1].mean(), -m.bounds[0, 2]])
    assert abs(m.volume / vol - 1) < 1e-6 and m.is_watertight, name
    pitch = 0.2 if m.extents.max() <= 100 else 0.25                  # print_check's voxel pitch and layer centres
    return m, sum(layer_area(m, (k + 0.5) * pitch) for k in (0, 1)) / 2


def layer_area(m, z):
    """Area of the section at height z (Green's theorem; each segment turned so its face normal points right =
    outside)."""
    seg, fi = trimesh.intersections.mesh_plane(m, [0, 0, 1], [0, 0, z], return_faces=True)
    if len(seg) == 0:
        return 0.0
    p1, p2 = seg[:, 0, :2], seg[:, 1, :2]
    t, n = p2 - p1, m.face_normals[fi, :2]
    flip = (t[:, 1] * n[:, 0] - t[:, 0] * n[:, 1]) < 0
    p1[flip], p2[flip] = p2[flip].copy(), p1[flip].copy()
    return float(0.5 * np.sum(p1[:, 0] * p2[:, 1] - p2[:, 0] * p1[:, 1]))


def main():
    out, title, parts = sys.argv[1], sys.argv[2], sys.argv[3].split(",")
    man = {p["name"]: p for p in json.load(open("build/manifest.json"))["parts"]}
    contact = {r["part"]: r["contact_mm2"] for r in json.load(open("build/print_check.json"))}
    cmap = json.load(open("build/coupon_map.json"))
    root = os.path.join("hardware/batches", out)
    shutil.rmtree(root, ignore_errors=True)
    os.makedirs(os.path.join(root, "stl"))
    rows, coupons = [], []
    for i, n in enumerate(parts, 1):
        if n.startswith("coupon"):
            d, bed, sup, mat = (0, 0, -1), "平放（模型里的样子）", "无", "PLA"
            g = trimesh.load("build/stl/%s.stl" % n).volume * PO_DENS["PLA"]
        else:
            p = man[n]
            assert p["kind"] == "printed", n
            key, d, bed, _, zones = PO.lookup(n)
            mat, g = p["material"], p["mass_g"]
            sup = slicer_supports(zones, PO.ORIENT[key][3])
        m, bed_mm2 = turned(n, d)
        ref = contact.get(n, contact.get(n.replace("_r", "_l")))
        if ref is not None:
            assert abs(bed_mm2 / ref - 1) <= 0.03, (n, bed_mm2, ref)
        else:
            assert bed_mm2 > 100, (n, bed_mm2)
        fn = "%02d_%s.stl" % (i, n)
        m.export(os.path.join(root, "stl", fn))
        row = dict(no=i, file=fn, name=zh_name(n), mat=mat, g=g, size="%.0f x %.0f x %.0f" % tuple(m.extents),
                   fill=PO.fill(n), bed=bed, sup=sup, bed_mm2=bed_mm2, ref=ref)
        (coupons if n.startswith("coupon") else rows).append(row)
        print(
            "%-22s %-8s %6.1f g  %-16s bed %7.1f mm2 (print_check %s)" % (fn, mat, g, row["size"], bed_mm2, ref),
            flush=True,
        )
    pla = sum(r["g"] for r in rows if r["mat"] == "PLA")
    tpu = sum(r["g"] for r in rows if r["mat"] != "PLA")
    cg = sum(r["g"] for r in coupons)
    L = [
        "# 小鸡轮腿 · %s" % title,
        "",
        "按表中方向打印。先在车外确认 K1 接口与托板支柱间隙。",
        "",
        "- 共 %d 个文件，每个文件打 1 件：PLA 约 %.0f g（另有试块约 %.0f g），TPU 95A 约 %.0f g。"
        % (len(parts), pla, cg, tpu),
        "- STL 已经按打印方向摆好，贴床面在 z = 0，单位 mm。导入后不要旋转、不要缩放。",
        "- 通用：0.4 喷嘴，0.2 层高。支撑按表里每个件写的来。",
        "- 孔大了或小了，调切片软件的 X-Y 孔洞补偿，不要改模型。",
        "",
    ]
    if coupons:
        L += ["## 第 1 步：打印公差试块并试装", "",
              "| 文件 | 名称 | 材料 | 墙 / 填充 | 尺寸 mm |", "|---|---|---|---|---|"]
        L += ["| %s | %s | %s | %s | %s |" % (r["file"], r["name"], r["mat"], r["fill"], r["size"]) for r in coupons]
        L += [
            "",
            "孔板上切了斜角的那个角是 1 号孔，第一排 1-6，第二排 7-11；"
            "三个圆环按孔径分：A 最大（D46.4）、B 中间（D43.2）、C 最小（D20.2）。",
            "",
            "| 编号 | 尺寸 / 试装要求 |",
            "|---|---|",
        ]
        for c in cmap:
            en, zh = COUPON_ZH[c["no"]]
            assert c["what"].startswith(en), (c["no"], c["what"])
            L.append("| %s | %s |" % (c["no"], zh))
        L += [
            "",
            "试装合格后再打印结构件。孔径偏差较大时，调整切片软件的 X-Y 孔洞补偿，重新打试块验证。",
            "",
            "## 第 2 步：零件",
            "",
        ]
    L += [
        "| 文件 | 名称 | 材料 | g | 打印尺寸 mm（长 x 宽 x 高） | 墙 / 填充 | 贴床面（已摆好，核对用） | 支撑 / 注意 |",
        "|---|---|---|---|---|---|---|---|",
    ]
    L += [
        "| %s | %s | %s | %.1f | %s | %s | %s | %s |"
        % (r["file"], r["name"], r["mat"], r["g"], r["size"], r["fill"], r["bed"], r["sup"])
        for r in rows
    ]
    if tpu:
        L += ["", "轮胎用 TPU 95A 单独打。"]
    L += ["", "去除支撑并清理孔内残渣。按试块结果用 4.1 mm 钻头修整转轴孔，检查台阶螺丝能否顺畅转动。", ""]
    open(os.path.join(root, "README.md"), "w").write("\n".join(L))
    z = root + ".zip"
    with zipfile.ZipFile(z, "w", zipfile.ZIP_DEFLATED) as f:
        for dp, _, fs in os.walk(root):
            for fn in sorted(fs):
                f.write(os.path.join(dp, fn), os.path.relpath(os.path.join(dp, fn), "hardware/batches"))
    print("batch %s: %d files, PLA %.0f g + coupons %.0f g, TPU %.0f g -> %s (%.1f MB)" % (
        out, len(parts), pla, cg, tpu, z, os.path.getsize(z) / 1e6))


PO_DENS = {"PLA": 1.24e-3}

if __name__ == "__main__":
    main()
