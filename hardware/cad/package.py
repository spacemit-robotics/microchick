"""Print package: printed STLs + coupons + print table + purchased / fastener BOM + assembly order (Chinese)."""
import csv
import json
import os
import re
import shutil
import print_orient as PO
ROOT = os.environ.get("CHICK_ROOT", os.getcwd())
OUT = os.path.join(ROOT, "hardware", "reference", "print")
shutil.rmtree(OUT, ignore_errors=True)
os.makedirs(os.path.join(OUT, "stl"))
man = json.load(open(os.path.join(ROOT, "build/manifest.json")))
fchk = json.load(open(os.path.join(ROOT, "build/fastener_check.json")))
cmap = json.load(open(os.path.join(ROOT, "build/coupon_map.json")))

SETTINGS = {"通用": "0.4 喷嘴，0.2 层高；墙 / 填充见上表", "TPU95A": "只有两个轮胎"}

rows = []
for p in man["parts"]:
    if p["kind"] != "printed":
        continue
    key, down, bed, sup, zones = PO.lookup(p["name"])
    shutil.copy(os.path.join(ROOT, "build/stl", p["name"] + ".stl"), os.path.join(OUT, "stl", p["name"] + ".stl"))
    bb = p["bbox"]
    size = "%.0f x %.0f x %.0f" % (bb[3] - bb[0], bb[4] - bb[1], bb[5] - bb[2])
    rows.append([p["name"], p["material"], "%.1f" % p["mass_g"], size, bed, sup, PO.fill(p["name"])])
for c in ("coupon_holes", "coupon_rings"):
    shutil.copy(os.path.join(ROOT, "build/stl", c + ".stl"), os.path.join(OUT, "stl", c + ".stl"))
with open(os.path.join(OUT, "print_list.csv"), "w", newline="") as f:
    w = csv.writer(f, lineterminator="\n")
    w.writerow(
        ["file", "material", "mass_g", "size_mm (x y z, robot frame)", "orientation", "supports", "walls / infill"]
    )
    w.writerows(rows)

BOM = [  # item, qty, use, note
    ("达妙 DM-J3507-2EC", 2, "髋关节", "后端面 4x M3 (D41)，输出 6x M3 (D24)"),
    ("达妙 DM-H3510", 2, "轮子", "固定面 4x M3 (D36) + D20 止口，转子 6x M3 (D16)"),
    (
        "达妙 DM-IMU-L1 六轴 IMU",
        1,
        "姿态（BMI088 + EKF，可加热）",
        "36 x 26 x 9，4x M2.5 贯穿螺纹孔 31 x 22；USB-C 接 K1",
    ),
    ("SpacemiT MUSE Pi Pro (K1)", 1, "主控：平衡控制 + 上层", "树莓派孔位 58 x 49；USB 接 IMU 和 USB 转 CAN"),
    (
        "达妙 DM-USB2CAN（不要 FD 版）",
        1,
        "K1 到 4 个电机",
        "39 x 18；Linux 下是 /dev/ttyACM0（K1 内核没有 gs_usb / slcan）；双面胶贴在头部托板下面右侧",
    ),
    (
        "电机转接板 SH1.0 -> XT30 + GH1.25（达妙配件，单卖）",
        4,
        "电机电源进 XT30 分电、CAN 进总线",
        "或自己做线；CAN 终端用电机自带的，两只 H3510 打开",
    ),
    ("微雪 1.28 寸圆屏 (GC9A01)", 2, "眼睛", "D37.5，厚度按 5 mm 估"),
    ("小 MIPI 摄像头", 1, "嘴后面", "选配，需另配支架"),
    ("6S 850 mAh 锂电 (65x30x45)", 1, "电池", "XT30 + 平衡线走尾门"),
    ("6S 转 5 V 5 A 降压 (USB-C PD 输出)", 1, "K1 + 眼睛", "前挡板外侧，双面胶 / 扎带"),
    ("MOS 电子开关模块（自锁，>=10 A，6S）", 1, "总电源", "与降压模块一起安装"),
    ("D8 轻触按钮（面板螺母，板厚 <=4 mm）", 1, "开关按钮", "肚子底部 D8.2 孔，壳+垫台 4.0 mm"),
    ("20 mm 喇叭 + MEMS 麦克风", 1, "语音", "龙骨旁"),
    ("台阶螺丝 D4 x 8，M3 x 4 螺纹，头 D7 x 3", 6, "四连杆 U / K / C 轴", "按台阶直径、有效长度和螺纹规格选购"),
    ("M4 尼龙垫片 1.5 厚 (内 4.3 / 外 9)", 2, "U 轴：连杆和螺丝头之间", "连杆轴向余量 0.5"),
    (
        "热熔螺母 M3 x 4（全车只用这一种）",
        20,
        "龙骨 4、桅杆 4、U 凸台 2、大腿 K 2、连杆 C 2、身体翅膀凸台 6",
        "孔都是 D4.1；龙骨 / 桅杆 / U 凸台的孔深一些，压到和表面平就行；翅膀凸台从外侧压",
    ),
    ("M3 x 8 沉头内六角", 34, "J3507 后端面 8、底壳到龙骨 4、托板到桅杆 4、轮毂到 H3510 转子 12、翅膀 6", ""),
    ("M3 x 8 内六角圆柱头", 12, "大腿到 J3507 输出", ""),
    ("M3 x 10 内六角圆柱头", 13, "小腿到 H3510 8、底盘两半 5", ""),
    ("M3 六角螺母 (DIN 934, 2.4 厚)", 5, "底盘两半，右半边螺母槽", "+ 中强度螺纹胶"),
    (
        "M2.5 x 6 盘头（机牙）",
        8,
        "IMU 到隔板 4、K1 到托板柱 4",
        "IMU：从隔板下往上拧进壳体螺纹；K1：拧进 D2.2 底孔，自己攻出螺纹",
    ),
    ("磁铁 6 x 3 N52", 9, "头盖 4 对、尾门 1", "+ 1 片 D6 x 0.5 铁片"),
    ("魔术贴绑带 15 mm 宽，长约 30 cm", 1, "电池", "穿过电池底板两侧的槽，绕电池一圈"),
    ("XT30、硅胶线 18/24 AWG、CAN 线、SH1.0 线", 1, "接线", ""),
    ("USB-C 转 USB-A 线 30-40 cm（直头）", 1, "IMU 到 K1", "插头连护套不超过 23 mm；从隔板前面绕降压块侧面上去"),
    ("USB 线（按转 CAN 适配器的口）约 20 cm", 1, "USB 转 CAN 到 K1", ""),
    ("2.4G USB 手柄", 1, "RL 速度 / 高度指令 + 软件急停（一键电机失能）", "接收器插 K1 的 USB 口"),
    ("AB 胶 + 502", 1, "侧挡板、眼睛支架、磁铁", ""),
    ("4.1 mm 钻头", 1, "铰 6 个轴孔", ""),
]
with open(os.path.join(ROOT, "hardware/reference/bom_purchased.csv"), "w", newline="") as f:
    w = csv.writer(f, lineterminator="\n")
    w.writerow(["item", "qty", "use", "note"])
    w.writerows(BOM)

L = [
    "# 带屏参考结构 · 上下分壳",
    "",
    "本清单仅用于带屏参考结构，配套[采购清单](../bom_purchased.csv)。"
    "制作首页的小黄鸡，请看[前后分壳打印说明](../../print/README.md)。"
    "由 FreeCAD 模型生成（hardware/cad/cad_build.py）。所有 STL 单位 mm，机器人坐标系、站立姿态；切片时按下表摆放。",
    "",
    "## 0. 先打公差试块",
    "",
    "`stl/coupon_holes.stl` + `stl/coupon_rings.stl`，用 PLA 打一份（%s）。" % PO.fill("coupon_holes")
    + "孔板上打了斜角的那个角是 1 号孔，第一排 1-6，第二排 7-11：",
    "",
    "| 编号 | 尺寸 / 用途 |",
    "|---|---|",
]
for c in cmap:
    L.append("| %s | %s |" % (c["no"], c["what"]))
L += [
    "",
    "合格标准：1 号孔用 4.1 钻头铰过以后，台阶螺丝能转、不晃；2/3 热熔螺母压进去是正的；4 M2.5 螺丝能穿过；"
    "6 沉头螺丝头不高出表面（低 0.1-0.3 正常）；7 磁铁按进去不掉；8 M2.5 盘头拧得进、不滑牙；9 螺母放进去不转；"
    "11 按钮能穿过；"
    "A 环 J3507 推得进去、不晃；B 环套在 H3510 转子外面转得动；C 环 H3510 止口放得进去。"
    "不合格就先调切片软件的孔补偿，不要改模型。",
    "",
    "## 1. 打印件（%d 个文件，塑料 %.0f g）" % (len(rows), sum(float(r[2]) for r in rows)),
    "",
    "| 文件 | 材料 | g | 摆放 | 墙 / 填充 | 支撑 |",
    "|---|---|---|---|---|---|",
]
for r in rows:
    L.append("| %s | %s | %s | %s | %s | %s |" % (r[0], r[1], r[2], r[4], r[6], r[5]))
L += ["", "设置：" + "；".join("%s：%s" % kv for kv in SETTINGS.items()), "",
      "PLA 怕热（55-60 C 变软）：电机温度在控制程序里限到 50 C；IMU 加热关掉或设到 40 C 以下；别放太阳下、车里。"
      "PLA 比较脆：大腿 / 小腿 / 连杆多打一套备用。", "",
      "## 2. 采购件和螺丝", "", "| 名称 | 数量 | 用途 | 备注 |", "|---|---|---|---|"]
for b in BOM:
    L.append("| %s | %d | %s | %s |" % b)
L += ["", "## 3. 每颗螺丝（模型核对结果）", "",
      "螺纹啮合长度、螺丝尖到孔底还剩多少、螺丝头下面有多少是贴着零件的（座面）、"
      "直工具（内六角扳手 / 螺丝刀）从螺丝头往外能伸多长不碰东西。沉头按真实头径 M3 5.54-6.0 算。", "",
      "| 螺丝 | 数量 | 啮合 mm | 尖到孔底 mm | 座面 % | 工具空间 mm | 备注 |", "|---|---|---|---|---|---|---|"]
ZH = {  # screw type -> (Chinese name, note)
    "wing M3x8 csk": ("翅膀 M3x8 沉头", None),
    "J3507 back M3x8 csk": ("J3507 后端面 M3x8 沉头", "合底盘之前从分体面拧"),
    "chassis M3x10 socket + hex nut": ("底盘两半 M3x10 圆柱头 + 螺母", "啮合 = 整个螺母厚；螺丝尖伸出螺母 1.2"),
    "body to keel M3x8 csk": ("底壳到龙骨 M3x8 沉头", "肚子下面拧"),
    "tray to mast M3x8 csk": ("托板到桅杆 M3x8 沉头", "装 K1 之前拧"),
    "IMU M2.5x6 pan": ("IMU M2.5x6 盘头", "从隔板下往上拧进 IMU 壳体（螺纹 9 mm 贯穿）"),
    "K1 M2.5x6 pan": ("K1 M2.5x6 盘头", "D2.2 底孔，机牙螺丝在 PLA 里自己攻出螺纹"),
    "thigh to J3507 M3x8 socket": ("大腿到 J3507 输出 M3x8 圆柱头", ""),
    "calf to H3510 M3x10 socket": ("小腿到 H3510 M3x10 圆柱头", "小腿装上腿之前拧"),
    "U shoulder D4x8 M3 + M4 nylon washer 1.5": ("U 轴台阶螺丝 + 尼龙垫片", "连杆轴向余量 0.5"),
    "knee shoulder D4x8 M3": ("K 轴台阶螺丝", "小腿轴向余量 0.6"),
    "C shoulder D4x8 M3": ("C 轴台阶螺丝", "小腿轴向余量 0.6"),
    "hub to rotor M3x8 csk": ("轮毂到 H3510 转子 M3x8 沉头", "轮毂端面 5.5 厚"),
}
def span(rows, key):
    v = [float(re.search(key + r" ([0-9.]+)", x["note"]).group(1)) for x in rows]
    return "%.1f" % min(v) if min(v) == max(v) else "%.1f-%.1f" % (min(v), max(v))


seen = {}
for r in fchk["rows"]:
    k = r["name"]
    if k in seen:
        continue
    same = [x for x in fchk["rows"] if x["name"] == k]
    seen[k] = 1
    note = ZH[k][1]
    if note is None:                                      # wing: from the build notes
        note = "翅膀垫块 %s 厚，凸台孔深 %s，凸台伸出壳外 %s" % (
            span(same, "wing pad"), span(same, "hole"), span(same, "boss"))
    seat = [x["seat"] for x in same if x.get("seat") is not None]
    L.append(
        "| %s | %d | %s | %s | %s | %s | %s |"
        % (
            ZH[k][0],
            len(same) if r["qty"] == 1 else r["qty"],
            min(x["engage"] for x in same) if r["engage"] is not None else "-",
            min(x["depth_left"] for x in same) if r["depth_left"] is not None else "-",
            "%.0f" % (100 * min(seat)) if seat else "-",
            ">= %d" % min(x["tool_free_mm"] for x in same),
            note,
        )
    )
L += [
    "",
    "## 4. 装配顺序",
    "",
    "- [ ] 热熔螺母（全是 M3x4）：底盘两半（龙骨 4、桅杆 4、U 凸台 2），大腿 K 处 2，连杆 C 处 2，"
    "身体翅膀凸台 6（从外面压）",
    "- [ ] 6 个轴孔（连杆 U 孔、小腿 K / C 孔）用 4.1 钻头手铰一遍",
    "- [ ] J3507 装进底盘半边：插头那个平面朝下对准套筒下面的窗口；从分体面拧 4x M3x8 沉头",
    "- [ ] 现在就把 J3507 的两根 SH1.0 线插上（从套筒下窗口），IMU 装上以后这里就不好够了",
    "- [ ] 合底盘：右半边 5 个螺母槽放螺母（点螺纹胶），从左边拧 5x M3x10",
    "- [ ] IMU：带孔的顶面朝下贴隔板、USB-C 朝前，4x M2.5x6 从隔板下往上拧进壳体；USB-C 线先插好",
    "- [ ] 喇叭 / 麦克风（在 IMU 螺丝头下面，所以 IMU 之后装）",
    "- [ ] 魔术贴绑带先穿进电池底板两侧的槽（底盘放进身体以后手伸不到底板下面）",
    "- [ ] 底盘从头顶开口竖直放进身体，肚子下面拧 4x M3x8 沉头",
    "- [ ] 按钮装进肚子孔（螺母在里面）；电池放到电池底板上，后端顶住挡块，用预先穿好的绑带绕电池一圈扎紧；"
    "降压 + MOS 开关块斜着从开口放进去，贴在前挡板外侧",
    "- [ ] 眼睛支架 + 屏幕粘进身体；嘴和摄像头",
    "- [ ] 磁铁：4 对先两两吸在一起、标好朝向，一个压进托板柱顶、一个压进头盖磁铁座，各点一滴 502；"
    "尾门磁铁从尾门口压进身体尾门台阶的槽（槽口留 0.6 mm 给铁片），铁片粘在尾门内侧、对准槽口",
    "- [ ] USB2CAN 用双面胶贴在托板下面右侧（x -30..9、y -32..-14，离桅杆法兰 2 mm），先接好 CAN 线和 USB 线",
    "- [ ] 托板放到桅杆上，拧 4x M3x8 沉头；然后 K1 放到柱子上，拧 4x M2.5x6（顺序不能反，托板螺丝在 K1 下面）",
    "- [ ] K1 的 USB-A 口：IMU、USB2CAN、手柄接收器各一个",
    "- [ ] 侧挡板从两侧腿槽沿 -y 推进去，四周留 0.4 mm，用 AB 胶粘",
    "- [ ] 腿：连杆套到 U 台阶螺丝上（垫片在连杆和螺丝头之间）；大腿装到 J3507 输出盘，6x M3x8",
    "- [ ] 轮子模块（桌上装）：H3510 止口进小腿，接口窗口朝膝盖；小腿内侧拧 4x M3x10；"
    "轮毂套在转子上，6x M3x8 沉头；轮胎加热后撑到轮毂上，外侧顶到轮毂外挡边",
    "- [ ] 小腿装到 K、C：台阶螺丝从外面拧进 M3x4 热熔螺母",
    "- [ ] H3510 线：从窗口出来，绕过小腿边，贴小腿内侧到膝盖，再贴大腿内侧到侧挡板的线孔（建议路线，实装时整理）",
    "- [ ] 翅膀：每边 3x M3x8 沉头，从外面拧进身体凸台",
    "- [ ] 头盖（磁铁吸住）、尾门",
    "- [ ] 站立姿态设髋关节零位（轮轴在髋下 100 mm）",
    "",
    "## 5. 装配前需核对的尺寸",
    "",
    "- 按选用的屏幕、K1 散热器和摄像头支架实测高度，核对上壳净空",
    "- IMU 的 USB-C 口高度是估的（官方 3D 只有壳体：PCB 按在开口那一面、口中心离边 3 mm）；"
    "X / Y 正方向看壳体标识，在上位机里设安装方向（顶面朝下），设完重新做静止零偏校准",
    "- 模型按 10 mm 高的 USB2CAN 适配器留位，装机前核对实物高度、电机 SH1.0 插头和转接板方向",
    "- 降压 + MOS 开关块按 17 x 48 x 30 占位，必须斜着从头顶开口放进去；根据模块外形选择固定点并检查线束余量",
    "- 线束：只留了孔和建议路线，没有建模",
    "- J3507 输出盘上的 3 个 D3 定位销孔没用上，需要的话大腿可以加销",
]
open(os.path.join(OUT, "README.md"), "w").write("\n".join(L) + "\n")
print("printed files", len(rows), "plastic g", round(sum(float(r[2]) for r in rows), 1))
