"""Run the robot: microchick-run [--policy models/v5/policy.npz] [--no-rt]   (as root, in tmux)
Refuses to start while calibration is incomplete (microchick-check status).
Gamepad (or the web pad, src/microchick/teleop/webpad.py: calib ports.pad = "web"): START = motors on + hips to the
stand angle (robot held upright on the ground), START again = balance;
hold DEADMAN to drive with the sticks; H_UP / H_DOWN = body height; E-STOP = damp + off. Ctrl-C = same as E-STOP,
then exit (twice = off at once). Logs are under the robot's state directory."""
import argparse
import hashlib
import json
import math
import os
import signal
import sys
import time

from microchick.paths import ROOT, STATE

from microchick.control import onethread  # noqa: F401
import numpy as np

from microchick.calibration import calib as CAL
from microchick.control import config as C, presets
from microchick.control import controller as control
from microchick.drivers import dm_motor as dm
from microchick.drivers import ports
from microchick.policy import spec
from microchick.teleop import webpad
from microchick.drivers.gamepad import Gamepad
from microchick.drivers.imu import Imu


PAD_ATTACH = []  # Existing web pad server ports [http, cmd, status] for --pad-attach.


def open_hw(c):
    """-> (bus, imu, pad, clock, sleep_until, sleep) on the real devices of calib c."""
    bus = dm.MotorBus(ports.SerialPort(c["ports"]["can"]), [dm.Motor(n, s, m) for n, s, m in C.MOTORS])
    imu = Imu(port=c["ports"]["imu"], R_mount=c["imu"]["R_mount"], quat_conj=c["imu"]["quat_conj"])
    if PAD_ATTACH:
        pad = webpad.WebPad(spawn=False, http_port=PAD_ATTACH[0], cmd_port=PAD_ATTACH[1], status_port=PAD_ATTACH[2])
    else:
        pad = webpad.WebPad() if webpad.is_web(c["ports"].get("pad")) else Gamepad(c["ports"].get("pad"))
    return bus, imu, pad, time.monotonic, ports.sleep_until, time.sleep


def policy_check(policy, say, n=400):
    """Warm the policy up and time it in the context the loop runs in (after realtime()); refuse to start when a call
    can eat the tick - a slow policy trips RUN on its first tick or late (see onethread.py)."""
    o, ts = np.zeros(getattr(policy, "obs_dim", spec.OBS_DIM)), []
    for _ in range(n):
        t = time.perf_counter()
        policy(o)
        ts.append((time.perf_counter() - t) * 1e3)
    ts = sorted(ts[5:])  # the first calls are the warm-up
    say(
        "policy: p50 %.2f ms, max %.2f ms over %d calls (limit %.1f)"
        % (ts[len(ts) // 2], ts[-1], len(ts), C.POLICY_MAX_MS)
    )
    if ts[-1] > C.POLICY_MAX_MS:
        sys.exit(
            "policy too slow for the %d Hz loop: max %.2f ms >"
            " %.1f ms (BLAS threads? see src/microchick/control/onethread.py)"
            % (C.IO_HZ, ts[-1], C.POLICY_MAX_MS)
        )


def fric_fields(text, eps, hz, opt):
    """TAU[:EPS[:HZ[:W0:W1]]] -> ([tau, eps, hz], (w0, w1) or None)"""
    tf = [float(x) for x in text.split(":")]
    assert len(tf) in (1, 2, 3, 5), "%s TAU[:EPS[:HZ[:W0:W1]]]" % opt
    fw = None
    if len(tf) == 5:
        tf, fw = tf[:3], (tf[3], tf[4])
        assert 0.2 <= fw[0] <= 3.0 and 0.2 <= fw[1] <= 3.0, "%s W0 and W1 within 0.2..3 rad/s" % opt
    tf = tf + [eps, hz][len(tf) - 1:]
    assert 0.0 <= tf[0] <= 0.03 and 0.0005 <= tf[1] <= 0.02 and 0.2 <= tf[2] <= 20.0, (
        "%s TAU within 0.03, EPS 0.0005..0.02, HZ 0.2..20" % opt
    )
    return tf, fw


def FRIC_W_NOTE(fw):
    return (
        "; a wheel turning faster than %.1f..%.1f rad/s gets it in the direction it turns" % (fw[0], fw[0] + fw[1])
        if fw
        else ""
    )


def main(argv=None, devices=open_hw):
    ap = argparse.ArgumentParser()
    ap.add_argument("--policy", default=os.path.join(ROOT, "models/v5/policy.npz"))
    ap.add_argument("--calib", default=CAL.PATH)
    ap.add_argument("--log-dir", default=os.path.join(STATE, "logs"))
    ap.add_argument(
        "--v-follow",
        type=float,
        default=None,
        metavar="A_MAX",
        help="policy: the robot speed shown to the policy changes by at most A_MAX m/s2 (the LQR's speed follower; "
             "spec.vfollow_step_1)",
    )
    ap.add_argument(
        "--auto-trim",
        action="store_true",
        help="policy with position inputs: the pitch trim follows the position error (the LQR's bias; spec.trim_step)",
    )
    ap.add_argument("--fric", default=None, metavar="TAU[:EPS[:HZ[:W0:W1]]]",
                    help="policy: wheel friction compensation on top of the policy's wheel torques, as --lqr-fric")
    ap.add_argument(
        "--lqr-fric",
        default=None,
        metavar="TAU[:EPS[:HZ[:W0:W1]]]",
        help="LQR: wheel friction compensation, N m on top of the wheel commands in the direction of the slow part "
             "of the command (below HZ, default 2), reached at EPS (default 0.004); see lqr.py. With W0:W1 (rad/s, "
             "e.g. 0.6:1.0): a wheel that turns faster than W0 .. W0 + W1 gets TAU in the direction it turns "
             "instead (spec.fric_turn: no extra loop gain while the wheels turn)",
    )
    ap.add_argument(
        "--lqr-sweep",
        default=None,
        metavar="AMP:SECS,...",
        help="with --lqr: sine sweeps 2-40 Hz added to both wheel torques from 5 s after RUN, e.g. 0.008:20,0.02:20 "
             "(N m : s); read the log with tools/analysis/sweep_fit.py",
    )
    ap.add_argument("--jump", default=None, metavar="KP[@VX],...",
        help="with a policy: start 8 s after RUN, one 9 s cycle per value. Crouch for 4 s, extend at KP (2..30 N "
             "m/rad), retract in flight and extend for landing. KP@VX adds forward motion (up to 0.3 m/s). Stick or "
             "height input cancels the sequence")
    ap.add_argument(
        "--vx-lim",
        default=None,
        metavar="FWD[:BACK]",
        help="policy: full stick = FWD m/s forward, BACK backward (default %g both; a policy trained for it: up to "
             "%g; models/v13p4 with --late-wheel-angles: up to %g)" % (C.VX_LIM, C.VX_TOP, C.VX_TOP_FAST),
    )
    ap.add_argument(
        "--vx-acc",
        type=float,
        default=None,
        metavar="A",
        help="policy: the speed command ramps at A m/s2 (default %g)" % C.VX_ACC,
    )
    ap.add_argument(
        "--vx-brake",
        type=float,
        default=None,
        metavar="B",
        help="policy: the speed command goes towards standstill at B m/s2 (default: as --vx-acc). A gentle start "
             "and a short stop: 0.7 and 1.5",
    )
    ap.add_argument(
        "--vx-expo",
        type=float,
        default=None,
        metavar="E",
        help="policy: the stick's speed part through (1 - E) x + E x^3, 0..0.8 (0.5: half stick = 0.31 of full; "
             "default linear)",
    )
    ap.add_argument(
        "--a-lat",
        type=float,
        default=None,
        metavar="A",
        help="policy: the turn command is kept within A / speed command (m/s2 sideways), as in training (CHICK_A_LAT)",
    )
    ap.add_argument(
        "--yaw-hold",
        type=float,
        default=None,
        metavar="K",
        help="policy: with the turn stick centred and the speed command above %g m/s, keep the heading it was let "
             "straight at: the turn command gets -K x the heading off (1/s, at most config.YAW_HOLD_MAX rad/s). A "
             "turn, a slower stick or a jump releases it. Too little and it still drifts, too much and it "
             "weaves" % C.YAW_HOLD_VMIN,
    )
    ap.add_argument(
        "--jump-key",
        type=float,
        default=None,
        metavar="KP",
        help="with a policy and the web pad: in RUN the page's middle button is a jump key - the height goes down "
             "to the lowest, 0.4 s later the hips push with the stiffness KP (as --jump), legs up / down in the "
             "air, landing; the stick keeps driving all the time; a height button while it goes down cancels "
             "the jump",
    )
    ap.add_argument(
        "--jump-vmax",
        type=float,
        default=None,
        metavar="V",
        help="with --jump-key: the key also jumps while driving forward at up to V m/s of speed command (default "
             "%g, at most %g; backward stays at %g); during a jump the stick has this "
             "range" % (C.JKEY_V_MAX, C.JKEY_V_TOP, C.JKEY_V_MAX),
    )
    ap.add_argument(
        "--hip-thrust",
        default=None,
        metavar="V,V,...",
        help="with a policy: from 8 s after RUN one cycle of 9 s per value - height down to the lowest, 4 s later "
             "up to the highest at V m/s (0.03..0.6) with the hip speed sent along with the hip targets; the stick "
             "or a height button ends the plan",
    )
    ap.add_argument(
        "--lqr-hip-sweep",
        default=None,
        metavar="MRAD:SECS,...",
        help="with --lqr: sine sweeps 0.5-20 Hz on both hip targets together from 5 s after RUN, e.g. 10:40,20:40 "
             "(mrad up to 8 Hz, less above : s); read the log with tools/analysis/hip_fit.py",
    )
    ap.add_argument(
        "--lqr",
        default=None,
        metavar="GAINS.json",
        help="RUN with the LQR of src/microchick/policy/lqr.py instead of the policy (hips locked), e.g. "
             "config/lqr/skeleton.json",
    )
    ap.add_argument("--hip-scale", type=float, default=1.0,
                    help="RUN: scale of the policy's hip motion about the stand angle (0 = hips locked, wheels only)")
    ap.add_argument("--hold", action="store_true",
                    help="policy only: with the stick released, hold the place and heading (config.HOLD_*)")
    ap.add_argument(
        "--pitch-trim-deg",
        type=float,
        default=0.0,
        help="subtract this offset in degrees from the pitch observed by the policy to compensate for balance bias",
    )
    ap.add_argument(
        "--stop-return",
        action="store_true",
        help="policy with position inputs: after a stop the robot rolls back to where its position reference stopped",
    )
    ap.add_argument("--wheel-speed-1tick", action="store_true",
                    help="use the latest wheel speed sample without averaging (comparison only)")
    ap.add_argument("--late-wheel-angles", action="store_true",
        help="require two consecutive overspeed samples and limit torque using their mean. This delays the "
             "overspeed cutoff by one tick (5 ms)")
    ap.add_argument("--wheel-speed-reported", action="store_true",
        help="use the wheel speed the drives report (wrong with the wheels on the ground, see config.py) - only to "
             "compare with the default, the speed from the wheel angle")
    ap.add_argument("--cfg", default=None, metavar="NAME=VALUE,...",
                    help="debug: jump / airborne numbers of config.py (JUMP_..., AIR_...) for this run only")
    ap.add_argument(
        "--rise",
        action="store_true",
        help="START while the robot lies on its tail (leaning back ~44 deg, legs folded) = it stands up by itself: "
             "the wheels kick backward, it rolls 0.6-1.1 m backward; needs wheel grip (config.RISE_*). Policy with "
             "free hips only",
    )
    ap.add_argument(
        "--imu-accel",
        action="store_true",
        help="the IMU also sends its accelerometer; logged only (columns acc0..2), for tools/analysis/jump_fit.py",
    )
    ap.add_argument("--pad-attach", default=None, metavar="HTTP:CMD:STATUS",
                    help="use the HTTP and UDP ports of an existing web pad "
                         "instead of starting one")
    ap.add_argument(
        "--no-rt", action="store_true", help="skip SCHED_FIFO / CPU pinning / mlockall (default: on, needs root)"
    )
    a = ap.parse_args(argv)
    policy = digest = None
    if not a.lqr:
        if a.policy.endswith(".json"):
            from microchick.policy.teacher import LqrTeacher
            policy = LqrTeacher(a.policy)
            with open(a.policy, "rb") as file:
                digest = hashlib.sha256(file.read()).hexdigest()
        else:
            policy, digest = presets.load_policy(a.policy)
        if digest in C.FAST_POLICIES and any(
                opt is not None for opt in (a.jump_key, a.jump, a.jump_vmax, a.hip_thrust)):
            ap.error("high-speed policy: --jump-key, --jump, --jump-vmax and --hip-thrust are disabled")
        defaults = presets.defaults(policy.profile, digest)
        if defaults:
            friction, turn, follower = defaults
            a.fric = a.fric or "%g:%g:%g:%g:%g" % (friction + turn)
            a.auto_trim = True
            if a.v_follow is None:
                a.v_follow = follower

    for kv in (a.cfg.split(",") if a.cfg else []):
        k, v = kv.split("=")
        assert (
            k.startswith(("JUMP_", "AIR_"))
            and isinstance(getattr(C, k), (int, float))
            and not isinstance(getattr(C, k), bool)
        ), "--cfg: %s" % k
        setattr(C, k, type(getattr(C, k))(float(v)))
        print("config for this run: %s = %r" % (k, getattr(C, k)), flush=True)
    del PAD_ATTACH[:]
    if a.pad_attach:
        PAD_ATTACH.extend(int(x) for x in a.pad_attach.split(":"))
        assert len(PAD_ATTACH) == 3, "--pad-attach HTTP:CMD:STATUS"
    c = CAL.load(a.calib)
    miss = CAL.missing(c)
    if miss:
        print(f"标定未完成（{a.calib}），缺少 {', '.join(miss)}", file=sys.stderr)
        print(CAL.calibration_hint(a.calib), file=sys.stderr)
        sys.exit(CAL.EXIT_UNCALIBRATED)
    stamp = time.strftime("%Y%m%d-%H%M%S")
    os.makedirs(a.log_dir, exist_ok=True)
    base = os.path.join(a.log_dir, "run-" + stamp)
    lq = None
    if a.lqr:  # LQR mode needs no policy file: none is read, hashed or timed
        from microchick.policy import lqr
        lq = lqr.Lqr.load(a.lqr)                           # a bad gains file stops here, before any device is opened
        if a.lqr_fric:
            tf, fw = fric_fields(a.lqr_fric, 0.004, 2.0, "--lqr-fric")
            lq.g["tau_fric"], lq.g["fric_eps"], lq.g["fric_hz"] = tf
            lq.g["fric_w"] = fw
        if a.lqr_sweep:
            lq.excite = lqr.sweep_plan(a.lqr_sweep)
        if a.lqr_hip_sweep:
            assert not a.lqr_sweep, "--lqr-sweep or --lqr-hip-sweep, one at a time"
            lq.hip_excite = lqr.hip_sweep_plan(a.lqr_hip_sweep)

        def policy(o):
            raise RuntimeError("the policy is not loaded in LQR mode")
    a.v_follow = a.v_follow or 0.0
    meta = dict(
        columns=control.COLUMNS,
        calib=c,
        policy=None if lq else a.policy,
        policy_sha256=digest,
        config={k: getattr(C, k) for k in dir(C) if k.isupper()},
        start=stamp,
        hip_scale=a.hip_scale,
        lqr=lq.g if lq else None,
        lqr_sweep=lq.excite if lq else None,
        lqr_hip_sweep=lq.hip_excite if lq else None,
        hip_thrust=a.hip_thrust,
        jump=a.jump,
        jump_key=a.jump_key,
        wheel_speed="reported" if a.wheel_speed_reported else "angle",
        late_wheel_angles=a.late_wheel_angles,
        imu_accel=a.imu_accel,
        pitch_trim_deg=a.pitch_trim_deg,
        hold=a.hold,
        fric=a.fric,
        lqr_fric=a.lqr_fric,
        auto_trim=a.auto_trim,
        v_follow=a.v_follow,
    )
    json.dump(meta, open(base + ".json", "w"), indent=1, default=str)

    con = ports.Console(base + ".txt")
    web = []                                               # the web pad, when it is the pad: gets the event lines

    def say(line):
        con.say(line)
        for p in web:
            p.log(line)

    bus = imu = pad = ctl = None
    old_handler = signal.getsignal(signal.SIGINT)
    try:
        if not a.no_rt:
            say("realtime: " + ", ".join(ports.realtime(cpu=os.cpu_count() - 1)))
        if lq is None:
            policy_check(policy, say)
        bus, imu, pad, clock, sleep_until, sleep = devices(c)
        if hasattr(pad, "report"):
            web.append(pad)
            say("web pad: open %s on a phone / laptop in the same network" % pad.url())
        log = control.Logger(base + ".f32")
        ctl = control.Controller(bus, imu, pad, policy, c, clock, log=log, say=say)
        if hasattr(pad, "report") and any(ctl.padmap.get(k) != v for k, v in webpad.PADMAP.items()):
            # the web pad sends its own key numbers; the calibration's pad map may be a gamepad's (with
            # such a calibration the page's START did nothing)
            ctl.padmap = dict(webpad.PADMAP)
            say("pad: the web pad's own keys (the calibration's pad map is for a gamepad)")
        if a.imu_accel:
            ctl.acc_on = True
            say("accelerometer: logged (acc0..2), not used by the control")
        if lq is not None:
            ctl.lqr = lq
            say("LQR %s: K %s; hips locked, the policy is not loaded" % (a.lqr, [round(x, 3) for x in lq.K]))
            if lq.g.get("tau_fric"):
                say(
                    "LQR wheel friction compensation %.4f N m, full at %.4f, on the command below %.1f Hz"
                    % (lq.g["tau_fric"], lq.g.get("fric_eps", 0.004), lq.g.get("fric_hz", 2.0))
                    + FRIC_W_NOTE(lq.g.get("fric_w"))
                )
            if lq.hip_excite:
                e = lq.hip_excite
                say(
                    "LQR hip sweeps: %s, %g-%g Hz on both hip targets (full amplitude up to %g Hz), "
                    "from %.0f s after RUN, over after %.0f s"
                    % (
                        ", ".join("+-%.0f mrad for %.0f s" % (1000 * x[0], x[1]) for x in e["sweeps"]),
                        e["f0"],
                        e["f1"],
                        e["knee"],
                        e["t0"],
                        e["t0"] + sum(x[1] + e["gap"] for x in e["sweeps"]),
                    )
                )
            if lq.excite:
                e = lq.excite
                say("LQR sweeps: %s, %g-%g Hz on both wheels, from %.0f s after RUN, over after %.0f s" % (
                    ", ".join("+-%.3f N m for %.0f s" % x for x in e["sweeps"]), e["f0"], e["f1"], e["t0"],
                    e["t0"] + sum(x[1] + e["gap"] for x in e["sweeps"])))
            say(
                "LQR start (second START): pitch %.1f +- %.0f deg, wheels carrying the robot (hips >= %.2f N m); "
                "stops when a wheel passes %.0f rad/s"
                % (
                    math.degrees(lq.g["pitch0"]),
                    math.degrees(lq.g["start_pitch_max"]),
                    lq.g["load_tau_min"],
                    lq.g["w_trip"],
                )
            )
        if a.fric and lq is None:
            tf, ctl.fric_w = fric_fields(a.fric, spec.FRIC_EPS, spec.FRIC_HZ, "--fric")
            ctl.fric = tuple(tf)
            say(
                "wheel friction compensation under the policy: %.4f N m, full at %.4f, on the command below %.1f Hz"
                % ctl.fric
                + FRIC_W_NOTE(ctl.fric_w)
            )
        if a.hip_thrust or a.jump:
            assert not (a.hip_thrust and a.jump), "--hip-thrust or --jump, not both"
            assert lq is None, "--hip-thrust / --jump need a policy (the LQR keeps the hips at the stand angle)"
            items = (a.hip_thrust or a.jump).split(",")
            assert a.jump or "@" not in a.hip_thrust
            ctl.thrust = [float(x.split("@")[0]) for x in items]

            from microchick.policy.teacher import hip_table
            ht = hip_table()
            ctl.hip_tab = ([float(x) for x in ht[0]], [float(x) for x in ht[1]])
            if a.jump:
                ctl.jump = True
                ctl.jump_vx = [float(x.split("@")[1]) if "@" in x else 0.0 for x in items]
                assert all(0.0 <= v <= C.VX_LIM for v in ctl.jump_vx), "--jump KP@VX: VX 0..%g m/s" % C.VX_LIM
                assert ctl.thrust and all(C.JUMP_KP_MIN <= v <= C.JUMP_KP_MAX for v in ctl.thrust), (
                    "--jump: kp %g..%g each" % (C.JUMP_KP_MIN, C.JUMP_KP_MAX)
                )
                if any(ctl.jump_vx):
                    say("jumps driving forward at %s m/s from %.1f s before each push to %.1f s after" % (
                        ", ".join("%g" % v for v in ctl.jump_vx), C.JUMP_RUNUP, C.JUMP_RUNOUT))
                say(
                    "jumps: hip push kp %s from %.3f to %.3f m, the first %.0f s after RUN, one every %.0f s, "
                    "over after %.0f s"
                    % (
                        ", ".join("%g" % v for v in ctl.thrust),
                        C.H_LO,
                        C.H_HI,
                        C.THRUST_T0 + C.THRUST_WAIT,
                        C.THRUST_PERIOD,
                        C.THRUST_T0 + C.THRUST_PERIOD * len(ctl.thrust),
                    )
                )
            else:
                assert ctl.thrust and all(0.03 <= v <= C.THRUST_V_MAX for v in ctl.thrust), (
                    "--hip-thrust: 0.03..%g m/s each" % C.THRUST_V_MAX
                )
                say(
                    "hip thrusts: %s m/s from %.3f to %.3f m, the first %.0f s after RUN, one every %.0f s, "
                    "over after %.0f s"
                    % (
                        ", ".join("%.2f" % v for v in ctl.thrust),
                        C.H_LO,
                        C.H_HI,
                        C.THRUST_T0 + C.THRUST_WAIT,
                        C.THRUST_PERIOD,
                        C.THRUST_T0 + C.THRUST_PERIOD * len(ctl.thrust),
                    )
                )
        if a.jump_key is not None:
            assert not (a.hip_thrust or a.jump), "--jump-key or a plan (--jump / --hip-thrust), not both"
            assert lq is None, "--jump-key needs a policy (the LQR keeps the hips at the stand angle)"
            assert C.JUMP_KP_MIN <= a.jump_key <= C.JUMP_KP_MAX, "--jump-key: kp %g..%g" % (
                C.JUMP_KP_MIN,
                C.JUMP_KP_MAX,
            )
            assert web, "--jump-key needs the web pad (the jump button is on its page)"
            assert a.hip_scale == 1.0, "--jump-key needs free hips (no --hip-scale)"

            from microchick.policy.teacher import hip_table
            ht = hip_table()
            ctl.hip_tab = ([float(x) for x in ht[0]], [float(x) for x in ht[1]])
            ctl.jkey_kp, ctl.padmap = a.jump_key, dict(ctl.padmap, jump=webpad.KEY_JUMP)
            say(
                "jump key: in RUN the page's middle button = down to %.3f m, "
                "%.1f s later a push to %.3f m with hip kp %g; "
                "the stick keeps driving" % (C.H_LO, C.JKEY_SETTLE, C.H_HI, a.jump_key)
            )
            if a.jump_vmax is not None:
                assert C.JKEY_V_MAX <= a.jump_vmax <= C.JKEY_V_TOP, "--jump-vmax: %g..%g m/s" % (
                    C.JKEY_V_MAX,
                    C.JKEY_V_TOP,
                )
                ctl.jkey_vmax = a.jump_vmax
                say(
                    "jump key: also while driving forward, up to %.2f m/s of speed command (backward %.2f)"
                    % (ctl.jkey_vmax, C.JKEY_V_MAX)
                )
        else:
            assert a.jump_vmax is None, "--jump-vmax goes with --jump-key"
        if a.v_follow and lq is None:
            assert 0.2 <= a.v_follow <= 20.0, "--v-follow 0.2..20 m/s2"
            ctl.v_amax = a.v_follow
            say("speed follower: the speed shown to the policy changes by at most %.1f m/s2" % a.v_follow)
        if a.auto_trim and lq is None:
            assert ctl.pos, "--auto-trim needs a policy with position inputs"
            ctl.auto_trim = True
            say(
                "pitch trim adapts: follows the position error (%.2f rad per m s, within %.0f deg)"
                % (spec.TRIM_K, math.degrees(spec.TRIM_MAX))
            )
        if a.vx_lim or a.vx_acc or a.a_lat or a.vx_expo or a.vx_brake is not None:
            assert lq is None, "--vx-lim / --vx-acc / --vx-brake / --a-lat / --vx-expo: with a policy"
            v = [float(x) for x in (a.vx_lim or str(C.VX_LIM)).split(":")]
            assert len(v) <= 2, "--vx-lim FWD[:BACK]"
            fast = meta["policy_sha256"] in C.FAST_POLICIES
            assert not fast or a.late_wheel_angles or v[0] <= C.VX_TOP, (
                "--vx-lim above %.1f goes with --late-wheel-angles" % C.VX_TOP
            )
            ctl.set_speed_range(
                v[0],
                v[-1],
                a.vx_acc or C.VX_ACC,
                a.a_lat or 0.0,
                a.vx_expo or 0.0,
                a.vx_brake,
                C.VX_TOP_FAST if fast else C.VX_TOP,
            )
            jump_info = "jump key disabled" if a.jump_key is None else "jump key up to %.2f m/s" % ctl.jkey_vmax
            say(
                "stick: %.2f m/s forward, %.2f backward%s, ramp %.1f m/s2%s%s; %s"
                % (
                    ctl.vx_lim,
                    ctl.vx_back,
                    " (curve %.2f: half stick = %.2f m/s)" % (ctl.vx_expo, ctl.vx_lim * (0.5 - 0.375 * ctl.vx_expo))
                    if ctl.vx_expo
                    else "",
                    ctl.vx_acc,
                    ", brake %.1f m/s2" % ctl.vx_brake if ctl.vx_brake is not None else "",
                    ", turns within %.1f m/s2 sideways" % ctl.a_lat if ctl.a_lat else "",
                    jump_info,
                )
            )
        if a.yaw_hold is not None:
            assert lq is None, "--yaw-hold: with a policy"
            assert 0.5 <= a.yaw_hold <= 6.0, "--yaw-hold within 0.5..6 1/s"
            ctl.yaw_hold = a.yaw_hold
            say(
                "yaw hold: the stick straight above %.1f m/s keeps the heading (%.1f 1/s, at most %.2f rad/s of turn)"
                % (C.YAW_HOLD_VMIN, ctl.yaw_hold, ctl.yaw_hold_max)
            )
        ctl.hold = a.hold
        if a.rise:
            assert not a.lqr and a.hip_scale == 1.0, "--rise needs a policy with free hips (not --lqr, not --hip-scale)"
            ctl.rise_on = True
            say("stand-up on: START while it lies on its tail = it stands up by itself (keep 1.5 m free behind it)")
        if ctl.pos:
            say(
                "policy with position inputs (v7): it keeps its place by its own odometry%s"
                % (" (--hold is not used)" if a.hold else "")
            )
        elif a.hold:
            say("position hold on: stick released = back to where it stood (speed command within %.2f m/s)" % C.HOLD_V)
        assert abs(a.pitch_trim_deg) <= 6.0, "--pitch-trim-deg within +-6"
        ctl.pitch_trim = math.radians(a.pitch_trim_deg)
        if a.pitch_trim_deg:
            say("pitch trim %+.1f deg: the policy sees the pitch reduced by this" % a.pitch_trim_deg)
        if a.wheel_speed_reported:
            ctl.whl_from_angle = False
        say(
            "wheel speed: "
            + ("from the wheel angle" if ctl.whl_from_angle else "AS THE DRIVES REPORT IT (comparison only)")
        )
        if a.wheel_speed_1tick:
            ctl.whl_mean2 = False
        assert lq is None or not a.late_wheel_angles, "--late-wheel-angles is for a policy, not for --lqr"
        ctl.late_ok = a.late_wheel_angles
        if a.late_wheel_angles:
            say(
                "late wheel angles: the wheel speed limit needs two ticks in a row, "
                "the wheel torque's limit goes by two ticks"
            )
        if a.stop_return:
            ctl.stop_anchor = False
        if lq is None and ctl.pos:
            say(
                "after a stop: "
                + ("it stays where it came to rest" if ctl.stop_anchor else "roll back to the final commanded position")
            )
        if lq is None:
            say(
                "wheel speed for the policy: "
                + ("over two ticks" if ctl.whl_mean2 else "THE LAST TICK ONLY (comparison only)")
            )
        assert 0.0 <= a.hip_scale <= 1.0, "--hip-scale 0..1"
        ctl.hip_scale = a.hip_scale
        if a.hip_scale != 1.0:
            say("hip scale %.2f: the policy's hip motion about the stand angle is scaled (0 = locked)" % a.hip_scale)
        ctl.setup(sleep=sleep)
        # what this run really uses, after every option is applied (the file had the options as given
        # and config's defaults, not the speed range, the follower or the jump limit in force)
        meta["run"] = dict(
            argv=list(argv) if argv is not None else sys.argv[1:],
            vx_lim=ctl.vx_lim,
            vx_back=ctl.vx_back,
            vx_acc=ctl.vx_acc,
            vx_brake=ctl.vx_brake,
            a_lat=ctl.a_lat,
            vx_expo=ctl.vx_expo,
            v_amax=ctl.v_amax,
            jkey_kp=ctl.jkey_kp,
            jkey_vmax=ctl.jkey_vmax,
            auto_trim=ctl.auto_trim,
            fric=ctl.fric,
            fric_w=getattr(ctl, "fric_w", None),
            hold=ctl.hold,
            rise=ctl.rise_on,
            hip_scale=ctl.hip_scale,
            policy_every=ctl.policy_every,
            padmap=ctl.padmap,
            yaw_hold=ctl.yaw_hold,
        )
        json.dump(meta, open(base + ".json", "w"), indent=1, default=str)
        hits = []

        def on_sigint(sig, frm):
            hits.append(1)
            if len(hits) > 1:
                raise KeyboardInterrupt
            ctl.request_stop("Ctrl-C")

        signal.signal(signal.SIGINT, on_sigint)
        say("ready: START = motors on (hold the robot upright), START again = balance; E-STOP / Ctrl-C = off")
        last = last_web = clock()

        def status(ctl):
            nonlocal last, last_web
            now = clock()
            if web and now - last_web >= 0.1:
                last_web = now
                tilt = (ctl.s_last or {"tilt": math.inf})["tilt"]
                pad.report(state=ctl.state, tilt=round(tilt, 1) if tilt < 1e6 else None,
                           cmd=[round(float(x), 3) for x in ctl.cmd], late=ctl.n_late,
                           trot=[ctl.mot[n].t_rotor or 0 for n in control.NAMES],
                           jk=ctl.jkey_ph if ctl.jkey_kp is not None else None)
            if now - last >= 2.0:
                last = now
                ms = ctl.mot
                con.say("%9.3f %-4s tilt %4.1f  cmd %+.2f %+.2f %.3f  T rotor %s  late>%dms %d  policy %.2f ms" % (
                    now, ctl.state, (ctl.s_last or {"tilt": math.inf})["tilt"], ctl.cmd[0], ctl.cmd[1], ctl.cmd[2],
                    "/".join(str(ms[n].t_rotor) for n in control.NAMES), 1.5e3 / C.IO_HZ, ctl.n_late, ctl.pol_ms))

        control.run_loop(ctl, sleep_until, on_tick=status)
    finally:
        signal.signal(signal.SIGINT, old_handler)
        if ctl is not None:
            ctl.shutdown()
            getattr(bus.port, "flush", lambda: None)()     # the disable frames out of the OS buffer before exit
            sleep(0.05)
            ctl.log.close()
            say("trips: %s" % (ctl.trips or "none"))
        elif bus is not None:
            for m in bus.motors:
                bus.disable(m)
        for x in (imu, pad):
            if x is not None:
                try:
                    x.close()
                except Exception:
                    pass
        con.close()
    return ctl, base


def cli():
    main()


if __name__ == "__main__":
    cli()
