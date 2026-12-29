"""Bring-up and calibration (motors stay OFF throughout; results go to the robot's calib.json):
  microchick-check status        what is calibrated, what is missing
  microchick-check ports         find the DM-USB2CAN, the DM-IMU-L1 and the gamepad
  microchick-check motors        registers (PMAX / VMAX / TMAX, mode, timeout) + live feedback of the 4 motors
  microchick-check imu [--free]  mounting: robot upright and still, then nose down 30-60 deg; quaternion convention
  microchick-check gyro-cal      the module's own gyro bias calibration (robot still ~3 s, saved in the module)
  microchick-check signs         move each leg / wheel by hand as asked -> motor ids and directions
  microchick-check zero          hip angle from a caliper distance (hip motor centre -> wheel axle centre)
  microchick-check webpad        verify the browser controls on port 8080
  microchick-check pad           press / push what it asks -> button and axis codes
  microchick-check live          what the controller would see (tilt, roll, g, rates, hips, wheels), motors off
  microchick-check latency       CAN round trip (request -> motor feedback back on the K1) per motor, motors off
Order: ports, motors, latency, imu, signs, zero, webpad or pad, live.
The procedures take ask / sleep functions so tests can run them against the simulator."""
import argparse
import glob
import itertools
import json
import math
import time

from microchick.control import onethread  # noqa: F401
import numpy as np
from dm_imu import ImuError, ImuUSB

from microchick.calibration import calib as CAL
from microchick.control import config as C
from microchick.drivers import dm_motor as dm
from microchick.policy import spec
from microchick.drivers.imu import Imu

P = spec.P
CROUCH_DIR = 1.0 if P.joint_angles(P.leg_pose(P.Z_CROUCH))["hip"] > spec.HIP_STAND else -1.0


MOTORS = {"hip_l": "左髋", "hip_r": "右髋", "wheel_l": "左轮", "wheel_r": "右轮"}
STEPS = {
    "ports": ("串口", "ports"),
    "imu": ("IMU 姿态", "imu"),
    "signs": ("电机方向", "signs"),
    "hip_zero": ("髋关节零位", "zero"),
    "pad": ("遥控按键", "webpad"),
}


class CalibrationError(RuntimeError):
    """An expected operator or device error, shown without a traceback by the CLI."""


# ------------------------------------------------------------------ geometry
def hip_angle_at(d_mm):
    """Model hip angle for a distance d (mm) between the hip axis and the wheel axle (bisection over the leg height)."""
    def f(z):
        return math.hypot(*P.leg_pose(z)["W"]) - d_mm

    lo, hi = P.Z_EXT, P.Z_CROUCH                       # the model range; beyond it leg_pose does not converge
    if not (f(lo) > 0 > f(hi)):
        raise ValueError(f"读数 {d_mm:g} mm 超出腿长范围（约 {-hi:.0f} 到 {-lo:.0f} mm），请重新测量。")
    for _ in range(60):
        m = 0.5 * (lo + hi)
        if f(m) > 0:
            lo = m
        else:
            hi = m
    return P.joint_angles(P.leg_pose(0.5 * (lo + hi)))["hip"]


def axis_rotations():
    """The 24 proper rotations whose rows are +-unit axes."""
    out = []
    for perm in itertools.permutations(range(3)):
        for signs in itertools.product((1, -1), repeat=3):
            R = np.zeros((3, 3))
            for i in range(3):
                R[i, perm[i]] = signs[i]
            if np.linalg.det(R) > 0:
                out.append(R)
    return out


def rot_angle(A, B):
    return math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(A.T @ B) - 1) / 2))))


def solve_mounting(a_up, a_nose, free=False):
    """a_up: mean accelerometer (IMU frame) with the robot upright, a_nose: nose down 30-60 deg.
    -> (R_mount, residual deg, measured R). Rows of R_mount = robot axes in the IMU frame."""
    z = a_up / np.linalg.norm(a_up)
    b = a_nose / np.linalg.norm(a_nose)
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(z @ b)))))
    if tilt < 20:
        raise ValueError(f"向前低头角度只有 {tilt:.0f}°，请先把车身立直，再向前低头 30–60°。")
    x = -(b - (b @ z) * z)
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    Rm = np.array([x, y, z])
    best = min(axis_rotations(), key=lambda R: rot_angle(R, Rm))
    res = rot_angle(best, Rm)
    if free:
        return Rm, 0.0, Rm
    if res > 10:
        raise ValueError(f"IMU 与车身轴线相差 {res:.0f}°，请检查安装方向和两次姿势。"
                         "若 IMU 确实斜装，可加 --free 使用实测安装角。")
    return best, res, Rm


def quat_convention(imu, q, a):
    """Which quaternion convention makes the module's attitude agree with its accelerometer at rest."""
    g_acc = -a / np.linalg.norm(a)
    err = {}
    for conj in (False, True):
        imu.conj = conj
        err[conj] = math.degrees(math.acos(max(-1.0, min(1.0, float(imu.g_imu(q) @ g_acc)))))
    return err


# ------------------------------------------------------------------ device helpers
def open_bus(c):
    from microchick.drivers import ports
    return dm.MotorBus(ports.SerialPort(c["ports"]["can"]), [dm.Motor(n, s, m) for n, s, m in C.MOTORS])


def read_motors(bus, dur, sleep):
    """Mean raw motor angle (motor frame) of each motor over dur seconds, by refresh requests (motors off)."""
    acc = {m.name: [] for m in bus.motors}
    t_end = bus.clock() + dur
    while bus.clock() < t_end:
        for m in bus.motors:
            bus.refresh(m)
        sleep(0.01)
        n0 = {m.name: m.n_fb for m in bus.motors}
        bus.poll()
        for m in bus.motors:
            if m.n_fb != n0[m.name]:
                acc[m.name].append(m.q)
    missing = [n for n, v in acc.items() if not v]
    if missing:
        raise CalibrationError("以下电机没有反馈，请检查供电和 CAN 接线：" + "、".join(MOTORS[n] for n in missing))
    return {n: float(np.mean(v)) for n, v in acc.items()}


def read_imu(imu, dur, sleep):
    """Means over dur seconds: accel (IMU frame), quaternion (sign-aligned), gyro; gyro std."""
    A, Q, G = [], [], []
    t_end = imu.clock() + dur
    last = imu.dev._frames
    while imu.clock() < t_end:
        sleep(0.005)
        imu.poll()
        d = imu.dev._data
        if imu.dev._frames != last and d.accel is not None and d.quat is not None and d.gyro is not None:
            last = imu.dev._frames
            q = np.array(d.quat, float)
            if Q and q @ Q[0] < 0:
                q = -q
            A.append(d.accel), Q.append(q), G.append(d.gyro)
    if len(A) < 10:
        raise CalibrationError(f"IMU 在 {dur:.1f} 秒内只收到 {len(A)} 个样本，请检查连接。")
    q = np.mean(Q, 0)
    return np.mean(A, 0), q / np.linalg.norm(q), np.mean(G, 0), np.std(G, 0)


# ------------------------------------------------------------------ procedures
def proc_imu(imu, c, ask, sleep, free=False, say=print):
    imu.configure(outputs="accel,gyro,quat", interval_ms=C.IMU_INTERVAL_MS)
    ask("先把车身立直并保持水平，静止后按回车，继续扶稳 1 秒。")
    a1, q1, g1, gs1 = read_imu(imu, 1.0, sleep)
    ask("让车身向前低头 30–60°，保持静止后按回车，继续扶稳 1 秒。")
    a2, q2, g2, gs2 = read_imu(imu, 1.0, sleep)
    R, res, Rm = solve_mounting(a1, a2, free=free)
    imu.R, imu.Rl = R, R.tolist()
    e1, e2 = quat_convention(imu, q1, a1), quat_convention(imu, q2, a2)
    ok = [conj for conj in (False, True) if e2[conj] < 5.0 and e1[conj] < 5.0]
    say("IMU 到车身的旋转矩阵（v_robot = R v_imu）\n%s\n与实测姿态相差 %.1f°" % (R.astype(int) if not free else R, res))
    say("四元数与加速度计的夹角（原值 / 共轭），立直 %.1f° / %.1f°，低头 %.1f° / %.1f°"
        % (e1[False], e1[True], e2[False], e2[True]))
    if len(ok) != 1 or min(e2[not ok[0]], 90) < 10:
        raise CalibrationError("无法确定 IMU 四元数方向，请分别立直和向前低头 30–60°，采样时保持静止。")
    imu.conj = ok[0]
    g_up, g_nose = R @ imu.g_imu(q1), R @ imu.g_imu(q2)
    say("车身重力方向：立直 %s（应接近 0 0 -1），低头 %s（x 应为正）" % (np.round(g_up, 3), np.round(g_nose, 3)))
    if g_nose[0] <= 0.3:
        raise CalibrationError("低头时重力方向的 x 分量未超过 0.3，请检查姿势和 IMU 安装方向。")
    bias = np.abs(g1).max()
    say("静止时陀螺仪均值 %s rad/s，噪声 %s" % (np.round(g1, 4), np.round(gs1, 4)))
    if bias > 0.03:
        say("  陀螺仪零偏超过 0.03 rad/s，建议运行 microchick-check gyro-cal")
    c["imu"]["R_mount"], c["imu"]["quat_conj"] = R.tolist(), bool(imu.conj)
    CAL.mark(c, "imu")
    return c


def proc_signs(bus, c, ask, sleep, say=print):
    """Move one joint at a time by hand (motors off, robot lifted): the right motor id must move, in the expected
    model direction (hips: towards crouch = +model angle; wheels: forward = +)."""
    steps = [("hip_l", "左腿", 0.3, CROUCH_DIR), ("hip_r", "右腿", 0.3, CROUCH_DIR),
             ("wheel_l", "左轮", 2.0, 1.0), ("wheel_r", "右轮", 2.0, 1.0)]
    old = {n: c["motors"][n]["sign"] for n in c["motors"]}
    signs = {}
    say("架空车身，确认电机未使能。每次只动指定的腿或车轮。")
    for name, label, need, direction in steps:
        hip = name.startswith("hip")
        if hip:
            ask(f"{label}：先把腿拉长，留出收腿空间。扶稳后按回车记录起点。")
        else:
            ask(f"{label}：保持车轮静止，按回车记录起点。")
        q0 = read_motors(bus, 0.3, sleep)
        if hip:
            ask(f"{label}：把车轮向机身推，收腿约 30°。扶稳后按回车。")
        else:
            ask(f"{label}：向前转约半圈（轮子顶部朝车头移动），停稳后按回车。")
        q1 = read_motors(bus, 0.3, sleep)
        d = {n: q1[n] - q0[n] for n in q0}
        if all(abs(v) < need for v in d.values()):
            hint = "先把腿拉长，再向机身收腿约 30°" if hip else "向前转动车轮约半圈"
            raise CalibrationError(f"{label}没检测到动作，请{hint}。")
        mover = max(d, key=lambda n: abs(d[n]))
        if mover != name:
            raise CalibrationError(f"应移动{label}，但{MOTORS[mover]}的角度变化最大。请核对动作和电机 ID。")
        say(f"  {MOTORS[name]}转动了 {d[name]:+.2f} rad")
        signs[name] = int(direction * math.copysign(1.0, d[name]))
    for n, s in signs.items():
        c["motors"][n]["sign"] = s
    say("方向标定结果：" + "，".join(f"{MOTORS[n]} {v:+d}" for n, v in signs.items()))
    if any(old[n] != signs[n] for n in ("hip_l", "hip_r")) and "hip_zero" in c.get("done", {}):
        del c["done"]["hip_zero"]
        say("髋电机方向已改变，请重新运行 microchick-check zero 标定零位。")
    CAL.mark(c, "signs")
    return c


def proc_zero(bus, c, ask, sleep, measure, say=print):
    """Per hip: put the leg anywhere, measure the distance hip motor centre -> wheel axle centre with a caliper (mm),
    twice at different leg lengths; offset from the first, the second has to agree within 0.03 rad."""
    if "signs" not in c.get("done", {}):
        raise CalibrationError("请先用 microchick-check signs 完成方向标定。")
    say("用尺子量髋电机轴心到轮轴中心的直线距离。每条腿量两次，实际长度至少相差 15 mm。")
    say("提示中的长度只用于摆姿势，每次都要实际移动腿并测量。")
    offs = {}
    for name, side in (("hip_l", "左腿"), ("hip_r", "右腿")):
        sg = c["motors"][name]["sign"]
        got = []
        for k, pose in enumerate(("先把腿调到约 100 mm", "先把腿拉到约 140 mm"), 1):
            ask(f"{side}第 {k} 次：{pose} 并扶稳，按回车记录角度，再输入尺子的实际读数。")
            q = read_motors(bus, 0.3, sleep)[name]
            try:
                d = float(measure(f"{side}保持不动。请输入尺子量到的实际距离（mm，只填数字）："))
            except ValueError:
                raise CalibrationError("读数应为毫米数值，只填数字，不要输入单位。") from None
            if not math.isfinite(d):
                raise CalibrationError("请输入尺子的实际读数，不能使用无穷大或非数字。")
            got.append((hip_angle_at(d) - sg * q, d))
        delta = abs(got[1][1] - got[0][1])
        if delta < 15:
            raise CalibrationError(f"{side}两次读数只相差 {delta:.1f} mm，请调整腿长后重测，至少相差 15 mm。")
        if abs(got[0][0] - got[1][0]) > 0.03:
            raise CalibrationError(f"{side}两次读数与关节角度不一致。请实际改变腿长，扶稳后测量，并核对方向标定。")
        offs[name] = 0.5 * (got[0][0] + got[1][0])
    for n, o in offs.items():
        c["motors"][n]["offset"] = o
    CAL.mark(c, "hip_zero")
    return c


def proc_latency(bus, n=200, clock=time.monotonic, spin=lambda: None, say=print):
    """Round trip host -> USB2CAN -> motor -> USB2CAN -> host for refresh requests (motors off): an upper bound for
    the command delay plus the feedback delay. -> {motor: (p50, p99, max) in ms}."""
    out = {}
    for m in bus.motors:
        dts = []
        for _ in range(n):
            k0 = m.n_fb
            t0 = clock()
            bus.refresh(m)
            while m.n_fb == k0:
                spin()
                bus.poll()
                if clock() - t0 > 0.05:
                    raise CalibrationError(f"{MOTORS[m.name]}在 50 ms 内没有应答，请检查供电和 CAN 接线。")
            dts.append(clock() - t0)
        d = np.array(dts) * 1e3
        out[m.name] = (float(np.percentile(d, 50)), float(np.percentile(d, 99)), float(d.max()))
        say("  %s 往返延迟 p50 %.2f  p99 %.2f  最大 %.2f ms" % ((MOTORS[m.name],) + out[m.name]))
    return out


# ------------------------------------------------------------------ commands needing the real hardware
def cmd_ports(c):
    from microchick.drivers import ports
    from microchick.drivers.gamepad import find_pad
    cands = sorted(glob.glob("/dev/serial/by-id/*")) or sorted(glob.glob("/dev/ttyACM*"))
    print("串口：", "、".join(cands) or "未找到")
    imu_p = can_p = None
    for p in cands:
        t = None
        try:
            t = ports.RawSerial(p)
            v = ImuUSB(p, transport=t, timeout=0.3, retries=1).read_version()
            print(f"  {p} 检测到 DM-IMU，版本 {v}")
            imu_p = imu_p or p
            continue
        except (OSError, ImuError, ValueError):
            pass
        finally:
            if t is not None:
                t.close()
        sp = None
        try:
            sp = ports.SerialPort(p)
            bus = dm.MotorBus(sp, [dm.Motor(n, s, m) for n, s, m in C.MOTORS])
            for _ in range(5):
                for m in bus.motors:
                    bus.refresh(m)
                time.sleep(0.02)
                bus.poll()
            seen = [MOTORS[m.name] for m in bus.motors if m.n_fb]
            print(f"  {p} " + ("DM-USB2CAN，应答电机：" + "、".join(seen) if seen else "没有电机应答"))
            if seen:
                can_p = can_p or p
        except OSError:
            print(f"  无法读取 {p}，请检查接线和串口权限。")
        finally:
            if sp is not None:
                sp.close()
    pad = find_pad()
    by_id = sorted(glob.glob("/dev/input/by-id/*event-joystick"))
    print("实体手柄：", pad or "未检测到，使用网页遥控时可忽略")
    if not (imu_p and can_p):
        missing = "、".join(n for n, v in (("IMU", imu_p), ("USB2CAN", can_p)) if not v)
        raise CalibrationError(f"未检测到 {missing}，请检查 USB 连接、电机供电和 CAN 接线。")
    c["ports"].update(can=can_p, imu=imu_p, pad=by_id[0] if by_id else None)
    CAL.mark(c, "ports")
    return c


def cmd_motors(c):
    bus = open_bus(c)
    bus.read_limits()
    for m in bus.motors:
        regs = {k: bus.read_reg(m, rid) for k, rid in (("mode", dm.RID_CTRL_MODE), ("timeout", dm.RID_TIMEOUT),
                                                        ("master", dm.RID_MST_ID), ("slave", dm.RID_ESC_ID))}
        print(f"{MOTORS[m.name]}（{m.name}） PMAX {m.pmax:.4g} VMAX {m.vmax:.4g} TMAX {m.tmax:.4g} "
              f"命令 ID {regs['slave']}，反馈 ID {regs['master']}，超时设置 {regs['timeout']}，"
              + ("MIT 模式" if regs["mode"] == 1 else "请切换到 MIT 模式"))
    print("读取 8 秒电机反馈，依次显示角度、角速度、状态和温度。")
    t_end = time.monotonic() + 8.0
    while time.monotonic() < t_end:
        for m in bus.motors:
            bus.refresh(m)
        time.sleep(0.1)
        bus.poll()
        print("  " + "  ".join("%s %+7.3f %+6.2f %s %d/%d" % (MOTORS[m.name], m.q, m.dq, m.state, m.t_mos, m.t_rotor)
                               for m in bus.motors), end="\r")
    print()


def cmd_live(c):
    from microchick.control import controller as control
    from microchick.drivers.gamepad import Gamepad
    bus = open_bus(c)
    bus.read_limits()
    imu = Imu(port=c["ports"]["imu"], R_mount=c["imu"]["R_mount"], quat_conj=c["imu"]["quat_conj"])
    imu.configure(outputs="gyro,quat", interval_ms=C.IMU_INTERVAL_MS)
    try:
        pad = Gamepad(c["ports"].get("pad"))
    except OSError:
        pad = None

    class NoPad:
        lost, keys = False, {}

        def poll(self):
            return 0

    ctl = control.Controller(bus, imu, pad or NoPad(), None, c, time.monotonic, say=lambda s: None)
    print("电机保持未使能。低头时俯仰角应为正，左侧低时横滚角应为正，前推时轮速应为正。按 Ctrl+C 结束。")
    try:
        while True:
            for m in bus.motors:
                bus.refresh(m)
            time.sleep(0.05)
            bus.poll()
            imu.poll()
            s = ctl.sense(time.monotonic())
            if s["g"] is None:
                continue
            g = s["g"]
            if pad:
                pad.poll()
            print("倾角 %5.1f  俯仰角 %+6.1f  横滚角 %+6.1f  角速度 %s  "
                  "髋角 %+.3f %+.3f（站立 %.2f，范围 %.2f 到 %.2f）  轮速 %+6.1f %+6.1f  %s" % (
                s["tilt"], math.degrees(math.asin(max(-1, min(1, g[0])))),
                math.degrees(math.asin(max(-1, min(1, g[1])))),
                np.round(s["w"], 2), *s["hip"], spec.HIP_STAND, spec.HIP_LO, spec.HIP_HI, *s["dwhl"],
                ("手柄按键 %s 摇杆 %s" % ({k: v for k, v in pad.keys.items() if v}, pad.axes) if pad else "")),
                end="\r")
    except KeyboardInterrupt:
        print()


def cmd_pad(c):
    from microchick.drivers.gamepad import Gamepad, find_pad
    path = c["ports"].get("pad")
    pad = Gamepad(None if path == "web" else path)
    print("实体手柄：", find_pad())

    def wait_key(prompt, taken):
        print(prompt)
        pad.poll()
        pad.take_presses()
        while True:
            time.sleep(0.02)
            pad.poll()
            for k in pad.take_presses():
                if k in taken:
                    print(f"  按键 {k} 已分配，请换一个按键。")
                    continue
                print(f"  已记录按键 {k}")
                return k

    def wait_axis(prompt):
        input(prompt + "，先松手让摇杆回中，再按回车。")
        pad.poll()
        rest = {k: pad.axis(k, 0.0) for k in pad.axes}
        input("  按提示推到底，保持不动并按回车。")
        pad.poll()
        dev = {k: pad.axis(k, 0.0) - rest.get(k, 0.0) for k in pad.axes}
        if not dev or max(map(abs, dev.values())) < 0.5:
            raise CalibrationError("没检测到足够的摇杆动作，请先回中，再按提示推到底。")
        k = max(dev, key=lambda k: abs(dev[k]))
        print(f"  已记录摇杆轴 {k}，变化量 {dev[k]:+.2f}")
        return k, (1 if dev[k] > 0 else -1)

    m, taken = c["pad"], set()
    for key, text in (("start", "按下用于上电和启动平衡的按键。"),
                      ("estop", "按下急停键，请选择容易按到的大按键。"),
                      ("deadman", "按下行驶时要持续按住的按键，例如 L1。"),
                      ("h_up", "按下站高键。"), ("h_down", "按下蹲低键。")):
        m[key] = wait_key(text, taken)
        taken.add(m[key])
    m["vx_axis"], m["vx_sign"] = wait_axis("前后摇杆将向前推")
    m["wz_axis"], m["wz_sign"] = wait_axis("转向摇杆将向左推")
    CAL.mark(c, "pad")
    return c


def cmd_webpad(c, timeout=300.0, say=print, pad=None, sleep=time.sleep, clock=time.monotonic):
    """Mark the fixed web pad mapping only after every control has been seen. Motors stay off."""
    from microchick.teleop import webpad as W
    own = pad is None
    if own:
        pad = W.WebPad()
    say(f"在手机或电脑上打开 {pad.url()}。将摇杆依次向前、后、左、右推到底，再松手。"
        "然后长按上电，依次点急停、站高、蹲低。此步骤只检查按键，不使能电机。")
    keys = {W.KEY_START: "长按上电", W.KEY_ESTOP: "急停", W.KEY_H_UP: "站高", W.KEY_H_DOWN: "蹲低"}
    left = ["摇杆前推", "摇杆后拉", "摇杆左推", "摇杆右推", "松手归零", *keys.values()]
    pushed, t0, t_rep = False, clock(), -1.0
    try:
        while left:
            now = clock()
            if now - t0 > timeout:
                raise CalibrationError(f"网页标定超时，{timeout:.0f} 秒内未检测到：" + "、".join(left))
            pad.poll()
            got = [keys[k] for k in pad.take_presses() if k in keys]
            vx, wz, dm = pad.axis(W.AX_VX), pad.axis(W.AX_WZ), pad.keys.get(W.KEY_DEADMAN, 0)
            if dm:
                pushed = pushed or abs(vx) > 0.7 or abs(wz) > 0.7
                got += [n for n, ok in (("摇杆前推", vx > 0.7), ("摇杆后拉", vx < -0.7),
                                        ("摇杆左推", wz > 0.7), ("摇杆右推", wz < -0.7)) if ok]
            elif pushed and not pad.stale and vx == 0.0 and wz == 0.0:
                got.append("松手归零")
            for n in got:
                if n in left:
                    left.remove(n)
                    text = f"✓ {n}　" + ("还差：" + "、".join(left) if left else "全部通过")
                    say(text)
                    pad.log(text)
            if now - t_rep >= 0.1:
                t_rep = now
                cmd = [round(vx * C.VX_LIM, 3), round(wz * C.WZ_LIM, 3), spec.H_STAND]
                pad.report(state="CHECK", tilt=None, cmd=cmd, trot=[0], late=0)
            sleep(0.02)
        sleep(0.3)
    finally:
        if own:
            pad.close()
    c["ports"]["pad"] = "web"
    c["pad"] = dict(W.PADMAP)
    CAL.mark(c, "pad")
    return c


def show_progress(missing):
    # The individual pad fields are all configured by the same step.
    if not missing:
        print("标定已完成")
        return None
    pending = {name.split(".")[0] for name in missing}
    steps = [step for key, step in STEPS.items() if key in pending]
    print("待标定项：" + "、".join(label for label, _ in steps))
    return steps[0][1]


def show_status(c, path):
    print(json.dumps(c, indent=1, ensure_ascii=False))
    missing = CAL.missing(c)
    cmd = show_progress(missing)
    if cmd:
        print("标定前先停止遥控。前台按 Ctrl+C，系统服务用 systemctl stop chick-front。")
        print("网页标定与遥控共用 8080 端口。标定完成后再启动遥控。")
        if cmd == "imu":
            print("请先用", CAL.check_command("motors", path), "和", CAL.check_command("latency", path),
                  "核对电机和通信。")
        print("下一步运行", CAL.check_command(cmd, path))
    print("missing:", missing or "nothing")


def run_command(a):
    c = CAL.load(a.calib)

    def ask(prompt):
        return input(prompt + " ")

    if a.cmd == "status":
        return show_status(c, a.calib)
    if a.cmd != "ports" and not c["ports"]["can"]:
        raise CalibrationError("尚未识别串口，请先运行 " + CAL.check_command("ports", a.calib))
    if a.cmd == "zero" and "signs" not in c["done"]:
        raise CalibrationError("尚未标定方向，请先运行 " + CAL.check_command("signs", a.calib))
    if a.cmd == "ports":
        c = cmd_ports(c)
    elif a.cmd == "motors":
        cmd_motors(c)
        return
    elif a.cmd == "live":
        cmd_live(c)
        return
    elif a.cmd == "latency":
        bus = open_bus(c)
        bus.read_limits()
        proc_latency(bus)
        return
    elif a.cmd == "imu":
        imu = Imu(port=c["ports"]["imu"])
        c = proc_imu(imu, c, ask, time.sleep, free=a.free)
    elif a.cmd == "gyro-cal":
        imu = Imu(port=c["ports"]["imu"])
        ask("请将小车放在平稳的桌面或地面上，按回车后保持静止约 3 秒。")
        imu.dev.calibrate_gyro()
        print("陀螺仪零偏标定已完成。")
        return
    elif a.cmd == "signs":
        bus = open_bus(c)
        bus.read_limits()
        c = proc_signs(bus, c, ask, time.sleep)
    elif a.cmd == "zero":
        bus = open_bus(c)
        bus.read_limits()
        c = proc_zero(bus, c, ask, time.sleep, measure=input)
    elif a.cmd == "pad":
        c = cmd_pad(c)
    elif a.cmd == "webpad":
        c = cmd_webpad(c)
    CAL.save(c, a.calib)
    print(f"已保存标定结果到 {a.calib}")
    show_progress(CAL.missing(c))


class CheckParser(argparse.ArgumentParser):
    def error(self, message):
        self.exit(2, "标定命令或参数有误，请查看可用的项目和参数。\n重试命令：microchick-check --help\n")


def main(argv=None):
    ap = CheckParser(prog="microchick-check", usage=argparse.SUPPRESS, add_help=False,
                     formatter_class=argparse.RawDescriptionHelpFormatter,
                     description="用法：microchick-check <项目> [--calib 文件] [--free]\n"
                                 "首次使用请运行 microchick-check status。标定期间不使能电机。")
    steps = ap.add_argument_group("检查和标定项目")
    steps.add_argument("cmd", choices=("status", "ports", "motors", "latency", "imu", "gyro-cal",
                                       "signs", "zero", "pad", "webpad", "live"))
    options = ap.add_argument_group("选项")
    options.add_argument("-h", "--help", action="help", help="查看可用的项目和参数")
    options.add_argument("--free", action="store_true", help="IMU 斜装时使用实测安装角")
    options.add_argument("--calib", default=CAL.PATH, metavar="文件", help="标定文件路径")
    a = ap.parse_args(argv)
    try:
        return run_command(a)
    except (EOFError, KeyboardInterrupt):
        reason = "已中止本次操作。"
    except json.JSONDecodeError:
        reason = f"无法解析标定文件 {a.calib}，请检查文件内容。"
    except (CalibrationError, ValueError) as exc:
        reason = str(exc)
    except ImuError:
        reason = "IMU 通信失败，请检查串口连接和 IMU 供电。"
    except TimeoutError:
        reason = "设备应答超时，请检查电机供电、CAN 接线和电机 ID。"
    except OSError as exc:
        if exc.filename:
            reason = f"无法访问 {exc.filename}，请检查路径和权限。"
        elif a.cmd == "webpad":
            reason = "无法启动网页标定，请停止遥控服务并确认 8080 端口可用。"
        elif a.cmd == "pad":
            reason = "无法读取手柄，请检查接收器和手柄模式。"
        else:
            reason = "无法读写设备，请检查串口连接和权限。"
    retry = CAL.check_command(a.cmd, a.calib) + (" --free" if a.free else "")
    raise SystemExit(f"{reason}\n重试命令：{retry}") from None


if __name__ == "__main__":
    main()
