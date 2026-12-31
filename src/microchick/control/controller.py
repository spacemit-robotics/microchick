"""Robot runtime: one IO_HZ (200 Hz) loop - motor commands and their feedback, IMU, gamepad - with the policy every
POLICY_EVERY ticks (100 Hz, the training rate), a state machine and trips. Hardware-agnostic:
src/microchick/control/run.py gives it
the serial ports, src/microchick/simulation/checks.py the simulator.

States: IDLE (motors off, feedback by refresh) -START-> HOLD (motors on, hips ramp to the stand angle, wheels free;
the robot is held upright by hand) -START-> RUN (policy; with run.py --rise, START while it lies on its tail = HOLD
stands it up by the wheels and goes
to RUN by itself, config.RISE_*) ; any trip / e-stop / Ctrl-C in HOLD or RUN -> DAMP (hips and
wheels damped for DAMP_S) -> motors off -> IDLE. Model-frame values everywhere; calib maps them to each motor."""
import array
import collections
import gc
import math
import time

import numpy as np



from microchick.control import config as C
from microchick.drivers import dm_motor as dm
from microchick.policy import spec

IDLE, HOLD, RUN, DAMP = "IDLE", "HOLD", "RUN", "DAMP"
CODE = {IDLE: 0, HOLD: 1, RUN: 2, DAMP: 3}
NAMES = [n for n, _, _ in C.MOTORS]
COLUMNS = (
    ["t", "state", "late", "pol_ms"]
    + ["g%d" % i for i in range(3)]
    + ["w%d" % i for i in range(3)]
    + ["imu_age", "hip_l", "hip_r", "dhip_l", "dhip_r", "dwhl_l", "dwhl_r"]
    + ["tau_" + n for n in NAMES]
    + ["age_" + n for n in NAMES]
    + ["st_" + n for n in NAMES]
    + ["tmos_" + n for n in NAMES]
    + ["trot_" + n for n in NAMES]
    + ["vx", "wz", "h"]
    + ["a%d" % i for i in range(4)]
    + ["hipt_l", "hipt_r", "tauw_l", "tauw_r"]
    + ["whl_l", "whl_r"]  # wheel angles as the drives report them (rad, forward +, wrap at +-PMAX)
    + ["dwrep_l", "dwrep_r"]  # wheel speeds as the drives report them; dwhl_* = what the controller uses
    + ["pos_x", "pos_yaw"]  # position error shown to a policy with position inputs (m, rad; else 0)
    + ["air"]  # 1 while the airborne rule holds the wheels (a hop after a thrust)
    + [
        "kp_hip",
        "jump",
    ]  # jump: 1 push, 2 coast, 3 legs up, 4 legs down, 5 soft landing, 6 rising, 7 done
    + ["acc%d" % i for i in range(3)]
)  # accelerometer, robot frame (run.py --imu-accel; else NaN): 1 g up at rest, about 0 in free fall


class Logger:
    """Rows of float32 (COLUMNS). path None = keep in memory (simulation), else append to a raw .f32 file every
    flush_rows rows; read back with np.fromfile(path, np.float32).reshape(-1, len(COLUMNS)). For a file each row is
    turned
    into bytes as it comes: 200 rows at once took 4.4 ms on the K1 , most of a tick, and made the next tick late
    once a second (the late wheel angles of the logs)."""

    def __init__(self, path=None, flush_rows=200):
        self.path, self.rows, self.flush_rows = path, [], flush_rows
        self.f = open(path, "ab") if path else None
        self.buf, self.n_buf = bytearray(), 0
        self.all = []

    def write(self, row):
        if self.f is None:
            self.rows.append(row)
            return
        self.buf += array.array("f", row).tobytes()
        self.n_buf += 1
        if self.n_buf >= self.flush_rows:
            self.flush()

    def flush(self):
        if self.buf:
            self.f.write(self.buf)
            self.f.flush()
            self.buf, self.n_buf = bytearray(), 0
        if self.rows:
            self.all.append(np.asarray(self.rows, np.float32))
            self.rows = []

    def array(self):
        self.flush()
        return np.concatenate(self.all) if self.all else np.zeros((0, len(COLUMNS)), np.float32)

    def close(self):
        self.flush()
        if self.f:
            self.f.close()


class Controller:
    def __init__(self, bus, imu, pad, policy, calib, clock, log=None, say=print):
        self.bus, self.imu, self.pad, self.policy, self.clock = bus, imu, pad, policy, clock
        self.log, self.say = log, say
        self.mot = {m.name: m for m in bus.motors}
        assert sorted(self.mot) == sorted(NAMES), list(self.mot)
        self.sign = {n: float(calib["motors"][n]["sign"]) for n in NAMES}
        self.off = {n: float(calib["motors"][n]["offset"]) for n in NAMES}
        assert all(s in (-1.0, 1.0) for s in self.sign.values()), self.sign
        self.padmap = calib["pad"]
        self.state, self.t_state = IDLE, clock()
        self.events, self.trips = [], []
        self.cmd = [0.0, 0.0, spec.H_STAND]
        self.act = [0.0] * 4
        self.hip_t, self.tau = [spec.HIP_STAND] * 2, [0.0, 0.0]
        self.hip_scale = 1.0  # RUN: hip target = stand angle + hip_scale * (policy target - stand angle);
        self.hold_q0 = np.zeros(2)           # 0 = hips locked at the stand angle, the policy drives the wheels only
        self.lqr = None                      # control/lqr.Lqr: RUN = hips locked at the stand angle, LQR on the wheels
        self.n_tick, self.run_tick0 = 0, 0                                         # every tick; the policy is not asked
        self.n_late, self.max_late, self.pol_ms = 0, 0.0, 0.0
        self.stop_reason, self.finished = None, False
        self.t_roll = None                   # since when |roll| > ROLL_TRIP_DEG in RUN
        self.hold = False                    # position hold around the policy, see config.HOLD_*
        self.odo, self.hold_ref, self.hold_i = [0.0, 0.0], [0.0, 0.0], 0.0     # rolled (m) / turned (rad) in this RUN
        self.pitch_trim = 0.0                # rad: the policy is shown the gravity direction turned nose-up by this
        self.whl_from_angle = C.WHEEL_SPEED_FROM_ANGLE
        # Average two ticks so alternating sampling jitter cannot bias the policy at half the I/O rate.
        self.whl_mean2, self.dw_prev, self.dw2 = True, None, [0.0, 0.0]
        # Delayed wheel-angle mode uses two consecutive samples for the overspeed
        # check and their mean for torque limiting.
        self.late_ok, self.dw_last = False, [0.0, 0.0]
        # after a drive the robot stays where it comes to rest (the position reference is put there) instead of rolling
        # back to where the reference stopped; armed by a speed command, used once per stop
        self.stop_anchor, self.stop_arm = True, False
        self._whl = {
            n: dict(q=None, stamp=None, k=0, v=0.0, u=0.0, t=None, fresh=False) for n in ("wheel_l", "wheel_r")
        }  # u: angle, not wrapped
        # policies with position inputs (v7, spec.POS_DIM): position error by the odometry, see spec.pos_step
        self.pos = getattr(policy, "obs_dim", spec.OBS_DIM) == spec.OBS_DIM + spec.POS_DIM
        self.policy_every = max(
            1, int(round(C.IO_HZ / getattr(policy, "hz", C.IO_HZ / C.POLICY_EVERY)))
        )  # ticks per policy step
        self.odo0, self.pos_ref, self.pos_err = [0.0, 0.0], [0.0, 0.0], [0.0, 0.0]
        self.fric = None  # (tau, eps, hz): wheel friction compensation under the policy, spec.fric_step
        self.auto_trim = False  # pitch_trim follows the position error (spec.trim_step); policies with position inputs
        # run.py --vx-lim / --vx-acc / --a-lat: full stick forward / backward (m/s), the command's ramp (m/s2), and
        # |turn command| <= a_lat / |speed command| (m/s2 sideways; 0 = no limit) - as
        # src/microchick/simulation/env.py CHICK_A_LAT
        self.vx_lim, self.vx_back, self.vx_acc, self.a_lat = C.VX_LIM, C.VX_LIM, C.VX_ACC, 0.0
        self.vx_brake = None                 # run.py --vx-brake: the ramp towards standstill, None = vx_acc both ways
        self.vx_expo = 0.0                               # the stick's speed part: (1 - e) x + e x^3 (0 = linear)
        self.cmd_ref, self.cmd_moved = 0.0, -1e9  # the speed command when it last moved by JKEY_DV, and when
        # the measured speed (jkey_speed) of the last JKEY_VSTEADY; pitch - its low-pass
        self.v_hist, self.pitch_off = collections.deque(maxlen=int(round(C.JKEY_VSTEADY * C.IO_HZ))), 0.0
        # the speed the stick asks for (before a jump's limit), and what it asked when the jump key was pressed
        self.vx_goal, self.jkey_vx0 = 0.0, 0.0
        self.s_last = None  # Cache sense() for telemetry. Calling it twice would advance wheel_speed twice.
        # run.py --jump-vmax: key jumps up to this speed command forward (backward: JKEY_V_MAX)
        self.jkey_vmax = C.JKEY_V_MAX
        # speed follower on the wheel speeds shown to the policy (spec.vfollow_step_1); 0 = off
        self.v_amax, self.vf = 0.0, 0.0
        # run.py --yaw-hold: turn command per rad of heading off (1/s), its limit
        self.yaw_hold, self.yaw_hold_max = 0.0, C.YAW_HOLD_MAX
        # yaw integrated from the gyro in RUN, and the heading the straight stick holds
        self.heading, self.yaw_ref = 0.0, None
        self.fric_uf, self.tau_sent = 0.0, [0.0, 0.0]
        self.h_goal = spec.H_STAND           # height asked by the buttons; cmd[2] follows it at C.H_RATE
        self.thrust = None  # hip thrust plan (run.py --hip-thrust): speeds (m/s), one cycle each
        # cycle, rate of cmd[2] now, hip speed sent (rad/s)
        self.thrust_i, self.h_rate, self.hip_ff = -1, C.H_RATE, [0.0, 0.0]
        # height -> hip angle; hips on the table until
        self.hip_tab, self.thrust_until, self.h_prev = None, -1.0, spec.H_STAND
        self.air, self.air_on, self.air_until, self.air_n, self.air_t0, self.air_rel = (
            False,
            True,
            -1.0,
            0,
            0.0,
            [0.0, 0.0],
        )
        self.acc_on = False
        # --jump: the plan's values are push kp; 1 = pushing
        self.jump, self.jump_ph, self.jump_t0, self.jump_kp = False, 0, 0.0, 0.0
        self.hip_kp, self.hip_kd = spec.HIP_KP, spec.HIP_KV  # as sent to the hip drives this tick
        # take-off (flag), end of the push, expected time in the air
        self.jump_t1, self.jump_t2, self.jump_T = 0.0, 0.0, 0.0
        self.jump_t5, self.jump_sunk = 0.0, False  # legs down for the landing since; hips have given way
        self.jump_dn = [False, False]                               # legs down for the landing: this leg has come down
        self.jump_turn = 0.0  # legs go up for this long after take-off
        self.jump_t4, self.jump_tl = 0.0, 0.0  # legs on their way down since; last tick in the air with them down
        self.push_tau = 0.0  # N m on each wheel during this jump's push (push_torque)
        self.jump_vx, self.plan_vx = None, 0.0  # forward speed per jump of the plan; what the plan asks now
        self.air_wref, self.dw_avg = [0.0, 0.0], [0.0, 0.0]  # wheel speeds held in the air; low-passed wheel speeds
        # low-passed pitch on the ground (rad); the pitch a jump's flight holds
        self.pitch_lp, self.air_pitch0 = None, 0.0
        self.air_fwd = False
        # Jump key: push gain (None disables the key), phase (1 lowering, 2 jumping), press time.
        self.jkey_kp, self.jkey_ph, self.jkey_t = None, 0, 0.0
        # the height command is low since; the height to go back to after the jump
        self.jkey_low, self.jkey_back = None, spec.H_STAND
        self.air_rate = []  # the last pitch rates of that flight (rad/s)
        # (w0, w1): sign of the wheel speed while a wheel turns (spec.fric_turn)
        self.fric_w, self.fric_m = None, [0.0, 0.0]
        self.rise_on = False  # run.py --rise: START while lying on the tail = stand up (config.RISE_*)
        # 1 coming up, 2 braking; pitch / hips it lay at; has come up RISE_LIFT_DEG
        self.rise_ph, self.rise_th0, self.rise_q, self.rise_up = 0, 0.0, [0.0, 0.0], False
        self.rise_go = None  # the wheels work since
        self.rise_bud, self.rise_cap, self.rise_dw, self.rise_hold, self.rise_u, self.rise_n = (
            0.0,
            0.0,
            0.0,
            -1.0,
            0.0,
            0,
        )  # torque budget / its ceiling, last wheel speed, budget frozen until, last torque, grip losses
        self.damp_coast = False  # this DAMP leaves the wheels free
        self.t_estop = -1e9  # the last e-stop press (any state): START is ignored for ESTOP_LOCK_S after it
        # grip lost: torque at RISE_TAU_MIN until rise_hold; no grip check until
        self.rise_low, self.rise_sync = False, -1.0
        self.rise_t2 = 0.0                # braking since
        self.rise_sn = 0                  # ticks in a row with the wheels ahead of the robot
        self.rise_t0 = 0.0                # first torque of this stand-up, N m per wheel
        self.gc_found = 0

    # ------------------------------------------------------------ helpers
    def note(self, msg):
        t = self.clock()
        self.events.append((t, msg))
        self.say("%9.3f %-4s %s" % (t, self.state, msg))

    def to_motor_q(self, name, q):
        return self.sign[name] * (q - self.off[name])

    def mit(self, name, q, dq, kp, kd, tau):
        """Model-frame MIT command (q, dq, tau in the model frame; kp, kd unchanged by the sign)."""
        s = self.sign[name]
        self.bus.mit(self.mot[name], self.to_motor_q(name, q), s * dq, kp, kd, s * tau)

    def set_state(self, st, why=""):
        self.note("-> %s%s" % (st, (" (" + why + ")") if why else ""))
        self.state, self.t_state = st, self.clock()

    # ------------------------------------------------------------ setup / shutdown
    def setup(self, sleep):
        """Read every motor's PMAX / VMAX / TMAX (needed to pack commands), check MIT mode and the comm timeout,
        switch the motors off, configure the IMU. Fails closed."""
        self.bus.read_limits(sleep=sleep)
        for m in self.bus.motors:
            mode = self.bus.read_reg(m, dm.RID_CTRL_MODE, sleep=sleep)
            to = self.bus.read_reg(m, dm.RID_TIMEOUT, sleep=sleep)
            if mode != 1:
                raise RuntimeError("%s: control mode %s, not MIT (1): set it in 调试助手" % (m.name, mode))
            if not to:
                raise RuntimeError("%s: TIMEOUT register is 0 = the motor keeps the last command forever if this "
                                   "program dies; %s" % (m.name, C.MOTOR_TIMEOUT_NOTE))
            self.note("%s id %d/%d  PMAX %.4g VMAX %.4g TMAX %.4g  timeout reg %d" % (
                m.name, m.slave_id, m.master_id, m.pmax, m.vmax, m.tmax, to))
        for m in self.bus.motors:
            self.bus.disable(m)
        self.imu.configure(outputs="gyro,quat,accel" if self.acc_on else "gyro,quat", interval_ms=C.IMU_INTERVAL_MS)
        t_end = self.clock() + 1.0
        while self.clock() < t_end:
            for m in self.bus.motors:
                self.bus.refresh(m)
            sleep(0.01)
            self.bus.poll()
            self.imu.poll()
            if self.imu.sample() is not None and all(m.stamp is not None for m in self.bus.motors):
                return
        raise RuntimeError("no data within 1 s: IMU %s, motors without feedback: %s" % (
            "ok" if self.imu.sample() is not None else "none",
            [m.name for m in self.bus.motors if m.stamp is None]))

    def shutdown(self):
        for _ in range(3):
            for m in self.bus.motors:
                self.bus.disable(m)

    def request_stop(self, why):
        """Ctrl-C / end of a test: damp if the motors are on, then finish."""
        self.stop_reason = why
        if self.state == IDLE:
            self.finished = True

    # ------------------------------------------------------------ sensing
    def sense(self, now):
        """Plain floats / lists (numpy per-call overhead is most of the tick on the K1). ONCE per tick: wheel_speed
        counts
        its calls as ticks (a second call halves the next wheel speed) - anything else reads self.s_last."""
        s = {}
        smp = self.imu.sample()
        if smp is None:
            s["g"], s["w"], s["imu_age"] = None, None, math.inf
        else:
            s["g"], s["w"] = smp[0], smp[1]
            s["imu_age"] = now - smp[2] if smp[2] is not None else math.inf
        s["acc"] = self.imu.accel() if self.acc_on else None
        q, dq, tau, age = {}, {}, {}, {}
        for n in NAMES:
            m, sg = self.mot[n], self.sign[n]
            q[n], dq[n], tau[n] = sg * m.q + self.off[n], sg * m.dq, sg * m.tau
            age[n] = (now - m.stamp) if m.stamp is not None else math.inf
        s["hip"] = [q["hip_l"], q["hip_r"]]
        s["dhip"] = [dq["hip_l"], dq["hip_r"]]
        s["dwrep"] = [dq["wheel_l"], dq["wheel_r"]]
        s["whl"] = [q["wheel_l"], q["wheel_r"]]
        ang = self.wheel_speed(s)
        s["dwhl"] = ang if self.whl_from_angle else s["dwrep"]
        s["whl_fresh"] = [self._whl["wheel_l"]["fresh"], self._whl["wheel_r"]["fresh"]]
        s["whlu"] = [self._whl["wheel_l"]["u"], self._whl["wheel_r"]["u"]]
        s["tau"], s["age"] = tau, age
        s["tilt"] = math.degrees(math.acos(max(-1.0, min(1.0, -s["g"][2])))) if s["g"] is not None else math.inf
        return s

    def wheel_speed(self, s):
        """Estimate wheel speed from wrapped angle differences and elapsed command time.

        Fall back to tick intervals for feedback without a send timestamp.
        Mark a wheel fresh only when a new reply has arrived.
        """
        out = []
        for i, n in enumerate(("wheel_l", "wheel_r")):
            m, st = self.mot[n], self._whl[n]
            st["k"] += 1
            st["fresh"] = m.stamp is not None and m.stamp != st["stamp"]
            if st["fresh"]:
                if st["stamp"] is None:
                    st["v"] = s["dwrep"][i]
                else:
                    d = (s["whl"][i] - st["q"] + m.pmax) % (2.0 * m.pmax) - m.pmax
                    if m.t_send is not None and st["t"] is not None and m.t_send > st["t"]:
                        st["v"] = d / (m.t_send - st["t"])
                    else:
                        st["v"] = d * C.IO_HZ / st["k"]
                    st["u"] += d
                st["q"], st["stamp"], st["k"], st["t"] = s["whl"][i], m.stamp, 0, m.t_send
            out.append(st["v"])
        return out

    def check(self, s, now, late):
        """Trip reason in HOLD / RUN, or None."""
        if self.pad.lost:
            return "gamepad lost"
        if s["imu_age"] > C.IMU_STALE_S:
            return "IMU data stale (%.0f ms)" % (s["imu_age"] * 1e3)
        in_grace = self.state == HOLD and now - self.t_state < C.ENABLE_GRACE_S
        for n in NAMES:
            m = self.mot[n]
            if s["age"][n] > C.FB_STALE_S and not in_grace:
                return "no feedback from %s (%.0f ms)" % (n, s["age"][n] * 1e3)
            if m.state != 1 and not (in_grace and m.state == 0):
                return "%s state %s" % (n, dm.STATE.get(m.state, m.state))
            if m.t_rotor > C.ROTOR_TEMP_MAX:
                return "%s rotor %d C" % (n, m.t_rotor)
            if m.t_mos > C.MOS_TEMP_MAX:
                return "%s driver %d C" % (n, m.t_mos)
        lim = C.TILT_TRIP_DEG if self.state == RUN else C.HOLD_TILT_TRIP_DEG
        if s["tilt"] > lim:
            return "tilt %.0f deg" % s["tilt"]
        w = [abs(x) for x in s["dwhl"]]
        if self.late_ok:                     # over the limit on two new frames in a row (a repeated one does not count)
            w2 = [0.0, 0.0]
            for i in range(2):
                if s["whl_fresh"][i]:
                    w2[i] = min(w[i], self.dw_last[i])
                    self.dw_last[i] = w[i]
            w = w2
        if max(w) > C.WHEEL_SPEED_MAX:
            return "wheel speed %.0f rad/s" % max(w)
        if self.state == RUN:
            roll = math.degrees(math.asin(max(-1.0, min(1.0, s["g"][1]))))
            if abs(roll) <= C.ROLL_TRIP_DEG:
                self.t_roll = None
            elif self.t_roll is None:
                self.t_roll = now
            elif now - self.t_roll >= C.ROLL_TRIP_S:
                return "roll %.0f deg for %.1f s (hip sign / offset in calib.json? slope?)" % (roll, now - self.t_roll)
            lo, hi = spec.HIP_LO - C.HIP_MARGIN, spec.HIP_HI + C.HIP_MARGIN
            if min(s["hip"]) < lo or max(s["hip"]) > hi:
                return "hip angle %s out of %.2f..%.2f" % (np.round(s["hip"], 2), lo, hi)
            if late > C.LATE_TRIP_S:
                return "loop %.0f ms late" % (late * 1e3)
        if self.state == HOLD and now - self.t_state > C.HOLD_FOLLOW_GRACE:
            err = np.abs(np.asarray(s["hip"]) - self.hold_target(now))
            if err.max() > C.HOLD_FOLLOW_TRIP:
                return "hip does not follow its target (err %s rad): sign / offset in calib.json?" % np.round(err, 2)
        return None

    def start_problems(self, s, now):
        out = []
        if s["g"] is None or s["imu_age"] > C.IDLE_STALE_S:
            out.append("no IMU data")
        elif s["tilt"] > C.START_TILT_MAX_DEG and not (self.state == IDLE and self.rise_pose(s)):
            out.append(
                "tilt %.0f deg > %.0f: hold the robot upright%s" % (s["tilt"], C.START_TILT_MAX_DEG, self.rise_why(s))
            )
        for n in NAMES:
            m = self.mot[n]
            stale = C.IDLE_STALE_S if self.state == IDLE else C.FB_STALE_S
            if s["age"][n] > stale:
                out.append("no feedback from " + n)
            elif m.state != (0 if self.state == IDLE else 1):
                out.append("%s state %s" % (n, dm.STATE.get(m.state, m.state)))
            if m.t_rotor > C.ROTOR_TEMP_MAX or m.t_mos > C.MOS_TEMP_MAX:
                out.append("%s hot (%d / %d C)" % (n, m.t_mos, m.t_rotor))
        lo, hi = spec.HIP_LO - C.START_HIP_SLACK, spec.HIP_HI + C.START_HIP_SLACK
        if min(s["hip"]) < lo or max(s["hip"]) > hi:
            out.append(
                "hip angles %s outside %.2f..%.2f: hip_zero / signs in calib.json?" % (np.round(s["hip"], 2), lo, hi)
            )
        if self.pad.lost:
            out.append("gamepad lost")
        return out

    def rise_pose(self, s):
        """Lying on the tail as config.RISE_* expects, and a policy with free hips to hand over to."""
        if not self.rise_on or self.lqr is not None or self.hip_scale != 1.0 or s["g"] is None or s["w"] is None:
            return False
        pitch = math.degrees(math.atan2(s["g"][0], -s["g"][2]))
        roll = math.degrees(math.asin(max(-1.0, min(1.0, s["g"][1]))))
        return (
            C.RISE_PITCH_LO <= pitch <= C.RISE_PITCH_HI
            and abs(roll) <= C.RISE_ROLL_MAX
            and min(s["hip"]) >= C.RISE_HIP_MIN
            and max(abs(x) for x in s["w"]) <= math.radians(C.RISE_GYRO_MAX)
        )

    def rise_why(self, s):
        if not self.rise_on or s["g"] is None:
            return ""
        return (
            " (no stand-up: pitch %+.0f deg, roll %+.0f, hips %s - it starts from pitch %.0f..%.0f, "
            "roll within %.0f, hips above %.1f, lying still)"
            % (
                math.degrees(math.atan2(s["g"][0], -s["g"][2])),
                math.degrees(math.asin(max(-1.0, min(1.0, s["g"][1])))),
                np.round(s["hip"], 2),
                C.RISE_PITCH_LO,
                C.RISE_PITCH_HI,
                C.RISE_ROLL_MAX,
                C.RISE_HIP_MIN,
            )
        )

    def rise_step(self, s, now):
        """One tick of the stand-up (HOLD with rise_ph): -> wheel torques. Ends by itself: RUN, or a trip."""
        dt = 1.0 / C.IO_HZ
        th, w = math.atan2(s["g"][0], -s["g"][2]), s["w"][1]
        bal = math.radians(C.RISE_BAL_DEG) + self.pitch_trim
        dwm = 0.5 * (s["dwhl"][0] + s["dwhl"][1])
        v = C.WHEEL_R * (dwm + w)
        if self.rise_go is None:
            self.rise_go = now
            # the first torque: what holds the body where it leans (weight x wheel radius x tan of the angle to the
            # balance pitch),
            # no more than RISE_TAU0 - a start above it breaks the grip at once when it leans only a little (prop
            # at 15 deg)
            self.rise_t0 = max(min(C.RISE_TAU0, C.RISE_TAU_HOLD * math.tan(max(bal - th, 0.0))), C.RISE_TAU_MIN)
            self.rise_bud, self.rise_cap, self.rise_dw, self.rise_hold, self.rise_u, self.rise_n, self.rise_low = (
                self.rise_t0,
                C.RISE_TAU_MAX,
                v + C.RISE_L * w * math.cos(th - bal),
                -1.0,
                0.0,
                0,
                False,
            )
            self.rise_sn = 0
            self.rise_sync, self.rise_t2 = -1.0, now
        t = now - self.rise_go
        if th >= self.rise_th0 + math.radians(C.RISE_LIFT_DEG):
            self.rise_up = True
        why = None
        if max(abs(s["dwhl"][0]), abs(s["dwhl"][1])) > C.RISE_W_TRIP:
            why = "wheels at %.0f rad/s" % dwm
        elif not self.rise_up and (t >= C.RISE_LIFT_S or th < self.rise_th0 - math.radians(C.RISE_BACK_DEG)):
            why = "still down after %.2f s (pitch %+.0f deg, wheels %.0f rad/s, %d grip losses)" % (
                t,
                math.degrees(th),
                dwm,
                self.rise_n,
            )
        elif th < self.rise_th0 - math.radians(C.RISE_BACK_DEG):
            why = "fell back after %.2f s (pitch %+.0f deg, wheels %.0f rad/s, %d grip losses)" % (
                t,
                math.degrees(th),
                dwm,
                self.rise_n,
            )
        elif t > C.RISE_MAX_S:
            why = "not standing after %.1f s (pitch %+.0f deg, %.2f m/s)" % (t, math.degrees(th), v)
        if why:
            self.damp_coast = True               # avoid tipping back when the wheels are spinning
            self.trip("stand-up: " + why)
            return [0.0, 0.0]
        if self.rise_ph == 1:
            # the falling-over part of the motion is pitch + rate x RISE_TD (TD = the pendulum's own time, sqrt(l /
            # g)): the
            # wheels push until that is zero - from there the body coasts up to the balance pitch and arrives
            # without speed
            u = C.RISE_KP * ((th - bal) + C.RISE_TD * w)
            if th >= bal - math.radians(C.RISE_NEAR_DEG):
                self.rise_ph, self.rise_t2 = 2, now
                self.note(
                    "stand-up: up after %.0f ms (pitch %+.0f deg, %+.0f deg/s, %.2f m/s, %d grip losses), braking"
                    % (1000 * t, math.degrees(th), math.degrees(w), v, self.rise_n)
                )
        if self.rise_ph == 2:
            x = min(
                1.0, (now - self.rise_t2) / C.RISE_KV_S
            )  # the speed term (= lean forward and brake) comes in over this time
            u = C.RISE_KP * (th - bal) + C.RISE_KD2 * w + x * C.RISE_KV * min(max(v, -C.RISE_VCLIP), C.RISE_VCLIP)
            if (
                now - self.t_state >= C.RISE_HIP_S
                and abs(th - bal) < math.radians(C.RISE_HAND_DEG)
                and abs(w) < math.radians(C.RISE_HAND_RATE)
                and abs(v) < C.RISE_HAND_V
                and abs(self.rise_dw) < C.RISE_HAND_V
                and not self.rise_low
                and now - self.rise_t2 >= C.RISE_KV_S
            ):  # rise_dw: braking wheels that slide show less speed than the robot has
                self.note("stand-up: the policy takes over after %.0f ms (pitch %+.0f deg, %+.0f deg/s, %.2f m/s)" % (
                    1000 * t, math.degrees(th), math.degrees(w), v))
                self.enter_run(s, now)
                # the folded legs' height; the height command goes to the stand height at H_RATE
                self.cmd[2] = self.h_prev = spec.H_MIN
                self.rise_ph = 0
        # grip: the budget of the wheel torque. rise_dw = the robot's speed over the floor as the wheels can have
        # given it:
        # it follows the speed the wheels show (as if they rolled) no faster than RISE_A_MAX; wheels ahead of it in the
        # direction of their torque by RISE_SLIP = they have broken away
        vc = v + C.RISE_L * w * math.cos(
            th - bal
        )  # speed of the centre of mass: the floor's force moves that, not the axle
        if u * self.rise_u < 0:  # the torque turns round: wheels that were ahead of the floor fall back to it at
            self.rise_sync = now + C.RISE_SYNC_S  # once, which is no loss of grip - follow them for a moment
        if now < self.rise_sync:
            self.rise_dw, self.rise_low = vc, False
            self.rise_bud = max(self.rise_bud, self.rise_cap)
        else:
            self.rise_dw += min(max(vc - self.rise_dw, -C.RISE_A_MAX * dt), C.RISE_A_MAX * dt)
        slip = (vc - self.rise_dw) * (1.0 if self.rise_u > 0 else -1.0)
        # one tick over the line is a bump (or noise); two in a row is a wheel that spins
        self.rise_sn = self.rise_sn + 1 if slip > C.RISE_SLIP else 0
        if not self.rise_low and self.rise_sn >= 2:
            self.rise_n += 1
            # the ceiling never goes below the starting torque: a grip loss at a small torque was not made by the torque
            self.rise_cap = max(C.RISE_SPIN_CUT * abs(self.rise_u), self.rise_t0)
            self.rise_low, self.rise_hold = True, now + C.RISE_SPIN_HOLD
        elif self.rise_low and (slip < 0.5 * C.RISE_SLIP or now >= self.rise_hold):
            # the floor has the wheels again: back to just under the torque that broke them
            self.rise_low, self.rise_bud = False, self.rise_cap
        elif not self.rise_low:
            self.rise_cap = min(self.rise_cap + C.RISE_CAP_UP * dt, C.RISE_TAU_MAX)
            self.rise_bud = min(self.rise_bud + C.RISE_TAU_UP * dt, self.rise_cap)
        if self.rise_low:
            self.rise_bud = C.RISE_TAU_MIN
        u = min(max(u, -self.rise_bud), self.rise_bud)
        self.rise_u = u
        d = min(max(-C.RISE_KYAW * s["w"][2], -C.RISE_DMAX), C.RISE_DMAX)
        return [u - d, u + d]

    def hold_target(self, now):
        if self.rise_ph:                 # the stand-up: from where the hips lie to the folded end of the trained range
            x = min(1.0, max(0.0, (now - self.t_state) / C.RISE_HIP_S))
            x = x * x * (3 - 2 * x)
            q0 = np.asarray(self.rise_q)
            return q0 + (np.minimum(q0, spec.HIP_HI) - q0) * x
        x = min(1.0, max(0.0, (now - self.t_state) / C.HOLD_RAMP_S))
        x = x * x * (3 - 2 * x)
        return self.hold_q0 + (spec.HIP_STAND - self.hold_q0) * x

    # ------------------------------------------------------------ transitions
    def trip(self, why):
        if self.rise_ph:
            self.damp_coast = True  # any trip during the stand-up: the wheels coast (braking them pushes the body over)
        self.rise_ph = 0
        self.trips.append((self.clock(), why))
        self.set_state(DAMP, why)

    def on_start(self, s, now):
        if self.state == IDLE:
            faults = [n for n in NAMES if self.mot[n].state not in (None, 0, 1)]
            if faults:
                for n in faults:
                    self.bus.clear_error(self.mot[n])
                self.note("cleared errors on %s: press START again" % faults)
                return
            p = self.start_problems(s, now)
            if p:
                self.note("START refused: " + "; ".join(p))
                return
            self.hold_q0 = np.array(s["hip"])
            if self.lqr is not None:
                self.lqr.hold_reset()
            # leaning back with the legs folded = the stand-up, also inside START_TILT_MAX (a prop at ~15 deg);
            # upright (pitch above RISE_PITCH_HI) or legs not folded = the usual start in the hand
            self.rise_ph = 1 if self.rise_pose(s) else 0
            self.damp_coast = False
            if self.rise_ph:
                self.rise_th0, self.rise_q, self.rise_up, self.rise_go = (
                    math.atan2(s["g"][0], -s["g"][2]),
                    list(s["hip"]),
                    False,
                    None,
                )
            for n in NAMES:
                self.bus.enable(self.mot[n])
            if self.rise_ph:
                self.set_state(
                    HOLD,
                    "STAND-UP from pitch %+.0f deg: motors on, the wheels drive backward" % math.degrees(self.rise_th0),
                )
            else:
                self.set_state(HOLD, "motors on, hips to the stand angle in %.1f s" % C.HOLD_RAMP_S)
        elif self.state == HOLD and self.rise_ph:
            self.note("START ignored: standing up")
        elif self.state == HOLD:
            p = self.start_problems(s, now)
            if now - self.t_state < C.HOLD_RAMP_S:
                p.append("hips still ramping")
            if self.lqr is not None and s["g"] is not None:
                p += self.lqr.start_problems(s["g"])        # near the balance pitch, weight on the wheels
            if p:
                self.note("RUN refused: " + "; ".join(p))
                return
            self.enter_run(s, now)

    def enter_run(self, s, now):
        """RUN from HOLD: everything of a run starts from zero, the policy (or the LQR) has the robot from this tick."""
        self.cmd, self.h_goal = [0.0, 0.0, spec.H_STAND], spec.H_STAND
        self.thrust_i, self.thrust_ph, self.h_rate, self.hip_ff = -1, 0, C.H_RATE, [0.0, 0.0]
        self.thrust_until, self.h_prev = -1.0, spec.H_STAND
        self.air, self.air_until, self.air_n = False, -1.0, 0
        self.jump_ph, self.plan_vx, self.air_wref, self.dw_avg = 0, 0.0, [0.0, 0.0], [0.0, 0.0]
        self.pitch_lp = None
        self.jkey_ph, self.air_fwd = 0, False
        self.act = [float(x - spec.HIP_STAND) / spec.HIP_SCALE for x in self.hold_target(now)] + [0.0, 0.0]
        self.run_tick0, self.dw_prev, self.stop_arm = self.n_tick, None, False
        self.v_hist.clear()
        self.pitch_off, self.vx_goal = 0.0, 0.0
        self.t_roll = None
        self.odo, self.hold_ref, self.hold_i = [0.0, 0.0], [0.0, 0.0], 0.0
        self.heading, self.yaw_ref = 0.0, None
        self.odo0, self.pos_ref, self.pos_err = spec.odometry_1(s["whlu"], s["g"]), [0.0, 0.0], [0.0, 0.0]
        self.fric_uf, self.fric_m = 0.0, [0.0, 0.0]
        self.vf = 0.0
        if self.lqr is not None:
            self.lqr.reset()
        self.damp_coast = False
        self.set_state(RUN, "LQR on, hips locked" if self.lqr is not None else "policy on")

    def buttons(self, s, now):
        pm = self.padmap
        presses = self.pad.take_presses()
        if pm["estop"] in presses or self.pad.keys.get(pm["estop"], 0):
            self.t_estop = now
            if self.state in (HOLD, RUN):
                self.trip("e-stop")
            return
        if pm["start"] in presses:
            if now - self.t_estop < C.ESTOP_LOCK_S:      # a START that was already on its way must not undo the e-stop
                self.note("START ignored: e-stop %.1f s ago (press it again)" % (now - self.t_estop))
            else:
                self.on_start(s, now)
        if self.state == RUN:
            if pm.get("jump") is not None and pm["jump"] in presses:
                self.key_jump_press(now)
            for code, dh in ((pm["h_up"], C.H_STEP), (pm["h_down"], -C.H_STEP)):
                if code in presses and self.jkey_ph == 1:
                    # a height button while the robot goes down for a key jump: no jump, back to the height it had
                    self.h_goal, self.h_rate, self.jkey_ph = self.jkey_back, C.H_RATE, 0
                    self.note("jump key: cancelled by a height button, height %.3f m" % self.h_goal)
                elif code in presses and self.jump_ph in (1, 2, 3, 4, 5, 6):
                    # Keep the landing trajectory in control of height until touchdown.
                    self.note("height button during a jump: height unchanged")
                elif code in presses:
                    self.h_goal = min(max(self.h_goal + dh, C.H_LO), C.H_HI)
                    self.note("height %.3f m" % self.h_goal)
                    self.thrust_stop("height button")

    def thrust_stop(self, why):
        if self.thrust and self.thrust_i < len(self.thrust):
            self.note("thrust plan stopped: %s" % why)
            self.thrust_i, self.plan_vx = len(self.thrust), 0.0
            if self.jump_ph not in (1, 2, 3, 4, 5, 6):    # a jump under way finishes its leg motion
                self.h_rate = C.H_RATE

    def thrust_plan(self, now):
        """The cycles of a --hip-thrust plan, by the time since RUN: down to H_LO, THRUST_WAIT later up to H_HI at the
        cycle's speed, then the normal rate; after the last cycle back to the stand height."""
        n = len(self.thrust)
        self.plan_vx = 0.0
        if self.thrust_i >= n:
            return
        t = now - self.t_state - C.THRUST_T0
        i = int(t // C.THRUST_PERIOD) if t >= 0 else -1
        if i > self.thrust_i:                                   # a new cycle (or the end)
            self.thrust_i, self.thrust_ph, self.h_rate = i, 0, C.H_RATE
            if i >= n:
                self.h_goal = spec.H_STAND
                self.note("thrust plan over, height %.3f m" % self.h_goal)
                return
            self.h_goal = C.H_LO
            self.note("%s %d of %d: down to %.3f m" % ("jump" if self.jump else "thrust", i + 1, n, C.H_LO))
        if 0 <= i < n:
            if self.jump_vx and C.THRUST_WAIT - C.JUMP_RUNUP <= t - i * C.THRUST_PERIOD < C.THRUST_WAIT + C.JUMP_RUNOUT:
                self.plan_vx = self.jump_vx[i]
            if self.thrust_ph == 0 and t - i * C.THRUST_PERIOD >= C.THRUST_WAIT and self.jump:
                self.air_wref = list(self.dw_avg)
                self.air_pitch0, self.air_rate = self.pitch_lp if self.pitch_lp is not None else 0.0, []
                self.air_fwd = bool(self.plan_vx)
                self.thrust_ph, self.h_goal, self.h_rate = 1, C.H_HI, C.JUMP_H_RATE
                self.jump_ph, self.jump_t0, self.jump_kp = 1, now, self.thrust[i]
                self.push_tau = self.push_torque(self.jump_kp)
                self.thrust_until = self.air_until = now + C.JUMP_HOLD
                self.note("jump %d: push to %.3f m, hip kp %g" % (i + 1, C.H_HI, self.thrust[i]))
            elif self.thrust_ph == 0 and t - i * C.THRUST_PERIOD >= C.THRUST_WAIT:
                self.thrust_ph, self.h_goal, self.h_rate = 1, C.H_HI, self.thrust[i]
                self.note("thrust %d: up to %.3f m at %.2f m/s" % (i + 1, C.H_HI, self.thrust[i]))
            elif self.thrust_ph == 1 and self.cmd[2] >= C.H_HI - 1e-9:
                self.thrust_ph, self.h_rate = 2, C.H_RATE

    def key_jump_press(self, now):
        """The pad's jump key (run.py --jump-key KP): the height goes down to H_LO at the normal rate, JKEY_SETTLE after
        it is there the hips push as in a plan's jump; the stick keeps driving all the time. Refused while a jump, its
        flight or the hold after it is under way."""
        if self.jkey_kp is None:
            return
        if self.jkey_ph or self.jump_ph or self.air or now < self.thrust_until or now < self.air_until:
            self.note("jump key: not now (a jump is under way)")
            return
        v = self.jkey_speed()
        if not -C.JKEY_V_MAX - 1e-9 <= self.cmd[0] <= self.jkey_vmax + 1e-9 or self.jkey_fast(v, True):
            self.note("jump key: not at %.2f m/s (command %.2f; limits %.2f forward, %.2f backward)" % (
                v, self.cmd[0], self.jkey_vmax, C.JKEY_V_MAX))
            return
        self.jkey_ph, self.jkey_t, self.jkey_low, self.jkey_back = 1, now, None, self.h_goal
        self.jkey_vx0 = self.vx_goal
        self.h_goal, self.h_rate = C.H_LO, C.H_RATE
        self.note("jump key: down to %.3f m" % C.H_LO)

    def jkey_speed(self):
        """The robot's speed as the low-passed wheel speeds show it, m/s."""
        return C.WHEEL_R * 0.5 * (self.dw_avg[0] + self.dw_avg[1])

    def jkey_fast(self, v, wait=False):
        """The wheels show more than a key jump pushes at; wait=True: more than it waits for (then it is given up). With
        a raised forward limit these differ: the robot overshoots a fresh command for a second or two, that passes."""
        over = C.JKEY_V_SLACK if self.jkey_vmax <= C.JKEY_V_MAX else C.JKEY_V_OVER if wait else C.JKEY_V_NEAR
        return v > self.jkey_vmax + over or v < -C.JKEY_V_MAX - C.JKEY_V_SLACK

    def v_span(self):
        """How much the measured speed moved within the last JKEY_VSTEADY (max - min, m/s); inf before that long in
        RUN."""
        h = self.v_hist
        return max(h) - min(h) if len(h) == h.maxlen else math.inf

    def jump_under_way(self, now):
        """A key jump from the press to the end of the hold after its landing: the stick drives no faster than
        JKEY_V_MAX."""
        return self.jkey_kp is not None and bool(
            self.jkey_ph or self.jump_ph or self.air or now < self.thrust_until or now < self.air_until
        )

    def key_jump(self, now):
        """A key jump under way (drive_command, every tick): 1 = going down / waiting low, 2 = the jump itself."""
        if self.jkey_ph == 1:
            if self.jkey_low is None and self.cmd[2] <= C.H_LO + 1e-9:
                self.jkey_low = now
            if (
                getattr(self.pad, "stale", False) or self.pad.lost
            ):  # nobody at the stick (it stopped, then jumped on its own)
                self.h_goal, self.h_rate, self.jkey_ph = self.jkey_back, C.H_RATE, 0
                self.note("jump key: given up, no data from the pad (press it again)")
            elif self.jkey_fast(self.jkey_speed(), True):  # e.g. pushed, or still rolling out of a fast run
                self.h_goal, self.h_rate, self.jkey_ph = self.jkey_back, C.H_RATE, 0
                self.note("jump key: given up, rolling at %.2f m/s" % self.jkey_speed())
            elif (
                self.jkey_low is not None
                and now - self.jkey_low >= C.JKEY_SETTLE
                and now - self.cmd_moved >= C.JKEY_STEADY
                and not self.jkey_fast(self.jkey_speed())
                and (self.jkey_vmax <= C.JKEY_V_MAX or self.v_span() <= C.JKEY_DVM)
            ):
                w = self.dw_avg
                self.air_wref = list(w)
                self.air_pitch0, self.air_rate = self.pitch_lp if self.pitch_lp is not None else 0.0, []
                self.air_fwd = max(abs(w[0]), abs(w[1])) > C.JKEY_FWD_W
                self.h_goal, self.h_rate = C.H_HI, C.JUMP_H_RATE
                self.jump_ph, self.jump_t0, self.jump_kp = 1, now, self.jkey_kp
                self.push_tau = self.push_torque(self.jump_kp)
                self.thrust_until = self.air_until = now + C.JUMP_HOLD
                self.jkey_ph = 2
                self.note(
                    "jump key: push to %.3f m, hip kp %g, wheels at %+.1f / %+.1f rad/s (%s); "
                    "speed within %.2f m/s over %.1f s, pitch %+.1f deg off its mean"
                    % (
                        C.H_HI,
                        self.jkey_kp,
                        w[0],
                        w[1],
                        "driving" if self.air_fwd else "standing",
                        self.v_span(),
                        C.JKEY_VSTEADY,
                        math.degrees(self.pitch_off),
                    )
                )
            elif now - self.jkey_t > C.JKEY_MAX:  # the command is at H_LO after (H_HI - H_LO) / H_RATE = 2.5 s at most
                self.h_goal, self.h_rate, self.jkey_ph = self.jkey_back, C.H_RATE, 0
                self.note(
                    "jump key: given up, %s"
                    % (
                        "the height command did not get down"
                        if self.jkey_low is None
                        else "the stick did not hold still"
                        if now - self.cmd_moved < C.JKEY_STEADY
                        else "the robot's speed did not settle"
                    )
                )
        elif self.jkey_ph == 2:
            if self.jump_ph in (1, 2) and self.h_rate == C.JUMP_H_RATE and self.cmd[2] >= C.H_HI - 1e-9:
                self.h_rate = C.H_RATE  # as thrust_plan does: the command is up, the push goes on by the drives
            if self.jump_ph in (0, 7):                  # landed and up again, no take-off, or the hold has run out
                self.jkey_ph, self.h_goal, self.h_rate = 0, self.jkey_back, C.H_RATE
                self.note("jump key: over, height %.3f m" % self.h_goal)

    def push_torque(self, kp):
        """Wheel torque for a jump's push (N m each, forward): driving forward the robot leaves the ground turning
        nose down, the more the faster it drives and the harder it pushes; through the ground this small torque
        takes that turn out before take-off (the reaction wheels then have little left to do). air_wref = the
        wheel speeds from before the push."""
        v = C.WHEEL_R * 0.5 * (self.air_wref[0] + self.air_wref[1])
        tau = min(max(C.JUMP_PUSH_TAU_V * v * min(kp, 10.0) / 10.0, -C.JUMP_PUSH_TAU_MAX), C.JUMP_PUSH_TAU_MAX)
        if tau:
            self.note("push torque %.1f mN m per wheel (%.2f m/s)" % (1000 * tau, v))
        return tau

    def air_rule(self, s, now, tw):
        """Wheel torques during a hop (only near a thrust: now < air_until, or already airborne). The hips' reported
        torque says whether the wheels carry the robot; while they do not, a balance torque only spins them up."""
        each = (-s["tau"]["hip_l"], -s["tau"]["hip_r"])
        load = each[0] + each[1]
        if not self.air:
            # Ignore low load while torque is still building at the start of a push.
            if (
                load < C.AIR_LOAD_OFF
                and now < self.air_until
                and not (self.jump_ph == 1 and now - self.jump_t0 < C.JUMP_PUSH_MIN)
            ):
                self.air, self.air_t0, self.air_n = True, now, 0
                if self.pos:
                    od = spec.odometry_1(s["whlu"], s["g"])
                    self.air_rel = [od[0] - self.odo0[0], od[1] - self.odo0[1]]
                self.note("airborne (hips carry %+.2f N m): wheels damped" % load)
        else:
            # while a jump moves the legs in the air their drives report torque without any ground under the wheels
            moving = self.jump_ph in (3, 4) and now - self.jump_t1 < 1.5 * self.jump_T + 0.2           # never for ever
            if self.jump_ph == 5:
                # Discard extension torque so it cannot be mistaken for contact load.
                each = tuple(e if d and w > -C.JUMP_DOWN_W else 0.0 for e, d, w in zip(each, self.jump_dn, s["dhip"]))
                load = each[0] + each[1]
            # Vibration can load one sensor in flight. Check both hips unless the total load is decisive.
            carried = (load > C.AIR_LOAD_ON and min(each) > C.AIR_LOAD_EACH) or load > C.AIR_LOAD_SURE
            self.air_n = self.air_n + 1 if carried and not moving else 0
            if self.air_n >= C.AIR_ON_TICKS or now >= self.air_until or (self.jump_ph == 5 and self.jump_sunk):
                self.air = False
                if (
                    self.jump_ph >= 5
                ):  # a jump has landed: the wheels stay with the balance, whatever the legs' rebound does
                    self.air_until = -1.0
                if self.pos:  # what the wheels turned in the air is not distance: the odometry goes on from take-off
                    od = spec.odometry_1(s["whlu"], s["g"])
                    self.odo0 = [od[0] - self.air_rel[0], od[1] - self.air_rel[1]]
                self.note(
                    "landed after %.0f ms%s"
                    % (
                        1000 * (now - self.air_t0),
                        ""
                        if self.air_n >= C.AIR_ON_TICKS
                        else " (legs pushed in)"
                        if self.jump_ph == 5 and self.jump_sunk
                        else " (window over)",
                    )
                )
        if (
            self.air
            and self.jump_ph in (3, 4, 5)
            and C.AIR_PITCH_KP
            and self.pitch_lp is not None
            and s["g"] is not None
            and (C.AIR_PITCH_FWD or not self.air_fwd)
        ):
            if C.AIR_SPIN_T and now >= self.jump_t1 + self.jump_T - C.AIR_SPIN_T:
                # the end of the flight: what the hold put into the wheels would meet the ground as a kick (and as
                # a turn
                # when one wheel lands first), so they go back to the ground's speed; the body turns again for this
                # short time
                return [
                    min(max(C.AIR_SPIN_KD * (r - w), -C.AIR_SPIN_TAU), C.AIR_SPIN_TAU)
                    for r, w in zip(self.air_wref, s["dwhl"])
                ]
            # In flight the free wheels act as reaction wheels. Accelerating
            # them forward pitches the body back towards the take-off angle.
            self.air_rate = (self.air_rate + [s["w"][1]])[-C.AIR_PITCH_AVG:]
            u = C.AIR_PITCH_KP * (math.atan2(s["g"][0], -s["g"][2]) - self.air_pitch0) + C.AIR_PITCH_KD * sum(
                self.air_rate
            ) / len(self.air_rate)
            u = min(max(u, -C.AIR_PITCH_TAU), C.AIR_PITCH_TAU)
            return [0.0 if w * u > 0 and abs(w) > C.AIR_PITCH_W else u for w in s["dwhl"]]
        if self.air:
            # Match the pre-jump wheel speed only until contact to allow prompt balance recovery.
            return [C.AIR_KD * (r - w) + (math.copysign(C.AIR_FRIC, r) if abs(r) > C.AIR_FRIC_W else 0.0)
                    for r, w in zip(self.air_wref, s["dwhl"])]
        return tw

    def jump_flight(self, now, s):
        """After the push of a jump: legs up while the robot rises, down again for the landing (the height command
        moves,
        the hips follow its table with the speed sent along). Timed by the flight expected from the hip speed at the
        push's end; the airborne flag (one tick old here) starts it."""
        if self.jump_ph == 2:
            if self.air:
                self.jump_t1 = now
                # the turn: the command must be back at the landing pose JUMP_READY before the expected landing
                t = 0.5 * (self.jump_T - C.JUMP_READY + (C.H_HI - C.JUMP_LAND_H) / C.JUMP_LEG_V)
                if C.JUMP_LEG_V * t > C.H_HI - C.JUMP_TUCK_H:
                    t = self.jump_T - C.JUMP_READY - (C.JUMP_LAND_H - C.JUMP_TUCK_H) / C.JUMP_LEG_V
                self.jump_turn = min(C.JUMP_TUCK_PART * self.jump_T, t)
                if self.jump_T >= C.JUMP_T_MIN and self.jump_turn >= C.JUMP_TURN_MIN:
                    self.jump_ph, self.h_goal, self.h_rate = 3, C.JUMP_TUCK_H, C.JUMP_LEG_V
                    self.note("off the ground, %.0f ms expected: legs up for %.0f ms (to %.3f m at most)" % (
                        1000 * self.jump_T, 1000 * self.jump_turn, C.JUMP_TUCK_H))
                else:
                    self.jump_ph, self.jump_t5, self.jump_sunk, self.jump_dn = 5, now, False, [False, False]
                    self.note("off the ground, %.0f ms expected: legs stay" % (1000 * self.jump_T))
            elif now - self.jump_t2 > C.JUMP_OFF_MAX:
                self.jump_ph = 7
                self.note("no take-off")
        elif self.jump_ph == 3 and now - self.jump_t1 >= self.jump_turn:
            self.jump_ph, self.h_goal, self.jump_t4 = 4, C.JUMP_LAND_H, now
        elif self.jump_ph == 4 and (abs(self.cmd[2] - self.h_goal) < 1e-9 or now - self.jump_t4 > C.JUMP_DOWN_MAX):
            self.jump_ph, self.h_rate, self.jump_t5, self.jump_sunk, self.jump_dn = (
                5,
                C.H_RATE,
                now,
                False,
                [False, False],
            )
        elif self.jump_ph == 5:
            # soft legs (tick()): the landing pushes them up. When that stops, the height command starts from where the
            # robot is and goes back to the stand height with the normal stiffness
            hip = 0.5 * (s["hip"][0] + s["hip"][1])
            if self.air or self.jump_tl < self.jump_t5:
                self.jump_tl = now
            for i in (0, 1):             # a leg has come down: seen extending, or near its target, or after long enough
                if (s["dhip"][i] < -C.JUMP_DOWN_W or s["hip"][i] - self.hip_of(self.cmd[2]) < C.JUMP_NEAR
                        or now - self.jump_t5 > C.JUMP_TURN_MAX):
                    self.jump_dn[i] = True
            if (
                now - self.jump_t5 >= C.JUMP_SETTLE
                and all(self.jump_dn)
                and hip - self.hip_of(self.cmd[2]) > C.JUMP_SINK
                and s["dhip"][0] + s["dhip"][1] > 2.0
            ):
                self.jump_sunk = True
            if (self.jump_sunk and s["dhip"][0] + s["dhip"][1] <= 0.0) or now - self.jump_tl > C.JUMP_SQUAT_MAX:
                # the command starts where kp 30 gives the torque the soft legs have now: no step in the hip torque
                h = self.h_of(hip - C.JUMP_LAND_KP * (hip - self.hip_of(self.cmd[2])) / spec.HIP_KP)
                self.cmd[2] = self.h_prev = h
                self.jump_ph, self.h_goal, self.h_rate = 6, spec.H_STAND, C.JUMP_RISE_V
                self.note("landing taken down to %.3f m, up to %.3f" % (h, self.h_goal))
        elif self.jump_ph == 6 and abs(self.cmd[2] - self.h_goal) < 1e-9:
            self.jump_ph, self.h_rate = 7, C.H_RATE

    def h_of(self, q):
        """height of a hip angle: hip_of() backwards (the angle falls as the height grows)."""
        hs, a = self.hip_tab
        q = min(max(q, a[-1]), a[0])
        k = 0
        while k < len(a) - 2 and a[k + 1] > q:
            k += 1
        return hs[k] + (hs[k + 1] - hs[k]) * (q - a[k]) / (a[k + 1] - a[k])

    def hip_of(self, h):
        """hip angle of a commanded height (the table the teacher uses), linear between its points."""
        hs, a = self.hip_tab
        h = min(max(h, hs[0]), hs[-1])
        k = min(int((h - hs[0]) / (hs[1] - hs[0])), len(hs) - 2)
        return a[k] + (a[k + 1] - a[k]) * (h - hs[k]) / (hs[k + 1] - hs[k])

    def set_speed_range(self, fwd, back, acc, a_lat, expo=0.0, brake=None, top=C.VX_TOP):
        """Full stick forward / backward (m/s), the command's ramp (m/s2), sideways limit of turns (m/s2, 0 = none), the
        ramp towards standstill (None = the same), the highest full stick allowed. The speed follower must let the shown
        speed change faster than the command does: at least 2 x the steeper ramp."""
        assert 0.1 <= back <= fwd <= top, "full stick: 0.1 <= backward <= forward <= %.1f m/s" % top
        assert 0.5 <= acc <= 3.0 and (not a_lat or 0.5 <= a_lat <= 4.0), "ramp 0.5..3 m/s2, sideways 0.5..4 m/s2"
        assert brake is None or 0.5 <= brake <= 3.0, "brake ramp 0.5..3 m/s2"
        assert 0.0 <= expo <= 0.8, "stick curve 0..0.8"
        self.vx_lim, self.vx_back, self.vx_acc, self.a_lat, self.vx_expo, self.vx_brake = (
            fwd,
            back,
            acc,
            a_lat,
            expo,
            brake,
        )
        acc = max(acc, brake or 0.0)
        if self.v_amax and self.v_amax < 2.0 * acc:
            self.v_amax = 2.0 * acc
            self.note("speed follower raised to %.1f m/s2 (2 x the command's ramp)" % self.v_amax)

    def drive_command(self):
        pm, dt = self.padmap, 1.0 / C.IO_HZ
        if self.thrust:
            if self.pad.keys.get(pm["deadman"], 0):
                self.thrust_stop("stick")
            self.thrust_plan(self.clock())
        turn = 0.0
        if self.pad.keys.get(pm["deadman"], 0):
            vx = self.pad.axis(pm["vx_axis"]) * pm["vx_sign"]
            vx = (1.0 - self.vx_expo) * vx + self.vx_expo * vx ** 3     # fine near the middle, full at the rim
            vx *= self.vx_lim if vx > 0 else self.vx_back
            turn = self.pad.axis(pm["wz_axis"])
            wz = turn * pm["wz_sign"] * C.WZ_LIM
            self.hold_ref = list(self.odo)                   # hold where the stick is let go
        elif self.hold and self.lqr is None and not self.pos:
            ex, eyaw = self.odo[0] - self.hold_ref[0], self.odo[1] - self.hold_ref[1]
            self.hold_i = min(max(self.hold_i + ex * dt, -C.HOLD_XI), C.HOLD_XI)
            vx = min(max(-C.HOLD_KP * ex - C.HOLD_KI * self.hold_i, -C.HOLD_V), C.HOLD_V)
            wz = min(max(-C.HOLD_KP_YAW * eyaw, -C.HOLD_WZ), C.HOLD_WZ)
        else:
            vx = wz = 0.0
        if (self.yaw_hold and self.lqr is None and self.pad.keys.get(pm["deadman"], 0) and not turn
                and abs(vx) >= C.YAW_HOLD_VMIN and not self.jump_under_way(self.clock())):
            # Capture the heading when steering returns to center, then bound the yaw correction.
            if self.yaw_ref is None:
                self.yaw_ref = self.heading
            wz += min(max(self.yaw_hold * (self.yaw_ref - self.heading), -self.yaw_hold_max), self.yaw_hold_max)
        else:
            self.yaw_ref = None                          # a turn (or slow, or in the air) = no heading held
        if self.plan_vx and not self.pad.keys.get(pm["deadman"], 0):     # the run-up of a KP@VX jump
            vx = self.plan_vx
        self.vx_goal = vx
        if (
            self.jkey_ph == 1
            and self.jkey_vmax > C.JKEY_V_MAX
            and abs(vx - self.jkey_vx0) > C.JKEY_DV_OFF
            and not (getattr(self.pad, "stale", False) or self.pad.lost)
        ):  # no data = no stick: key_jump gives up and says so
            # with a raised limit a moved stick calls the jump off
            self.h_goal, self.h_rate, self.jkey_ph = self.jkey_back, C.H_RATE, 0
            self.note(
                "jump key: given up, the stick moved (%+.2f -> %+.2f m/s); hold it and press again"
                % (self.jkey_vx0, vx)
            )
        if self.jkey_ph:  # after the stick's check: a stick let go in the tick of the push still calls it off
            self.key_jump(self.clock())
        acc = self.vx_acc
        if self.jump_under_way(self.clock()):    # Restrict commanded speed during a jump.
            vx, acc = min(max(vx, -C.JKEY_V_MAX), self.jkey_vmax), min(acc, C.VX_ACC)
        elif (
            self.vx_brake is not None and (vx - self.cmd[0]) * self.cmd[0] < 0.0
        ):  # towards standstill, a reversal too until it is there
            acc = self.vx_brake
        self.h_prev = self.cmd[2]
        self.cmd[2] += min(max(self.h_goal - self.cmd[2], -self.h_rate * dt), self.h_rate * dt)
        if self.h_rate > C.H_RATE:
            self.thrust_until = max(self.thrust_until, self.clock() + C.THRUST_HOLD)
            if self.jump_ph < 5:                 # not after the landing of a jump (air_rule)
                self.air_until = max(self.air_until, self.clock() + C.AIR_ARM_S)
        self.cmd[0] += min(max(vx - self.cmd[0], -acc * dt), acc * dt)
        if abs(self.cmd[0] - self.cmd_ref) > C.JKEY_DV:
            self.cmd_ref, self.cmd_moved = self.cmd[0], self.clock()
        self.cmd[1] += min(max(wz - self.cmd[1], -C.WZ_ACC * dt), C.WZ_ACC * dt)
        if self.a_lat:                           # fast = wide turns only
            wl = self.a_lat / max(abs(self.cmd[0]), self.a_lat / spec.WZ_MAX)
            self.cmd[1] = min(max(self.cmd[1], -wl), wl)

    # ------------------------------------------------------------ the tick
    def tick(self, late=0.0):
        now = self.clock()
        self.bus.poll()
        self.imu.poll()
        self.pad.poll()
        s = self.s_last = self.sense(now)
        if late > 1.5 / C.IO_HZ:
            self.n_late += 1
        self.max_late = max(self.max_late, late)
        self.buttons(s, now)
        if self.state in (HOLD, RUN):
            if self.stop_reason:
                self.trip(self.stop_reason)
            else:
                why = self.check(s, now, late)
                if why:
                    self.trip(why)
        st = self.state
        if st == IDLE:
            if self.n_tick % C.IDLE_REFRESH_EVERY == 0:
                for n in NAMES:
                    self.bus.refresh(self.mot[n])
        elif st == HOLD:
            self.hip_t = self.hold_target(now).tolist()
            self.tau = self.rise_step(s, now) if self.rise_ph else [0.0, 0.0]  # the stand-up may end in RUN or a trip
            if self.state != DAMP:
                for i, n in enumerate(("hip_l", "hip_r")):
                    self.mit(n, self.hip_t[i], 0.0, spec.HIP_KP, spec.HIP_KV, 0.0)
                for i, n in enumerate(("wheel_l", "wheel_r")):
                    self.mit(n, 0.0, 0.0, 0.0, 0.0, spec.wheel_cap_1(self.tau[i], s["dwhl"][i]))
            if self.lqr is not None:
                self.lqr.hold(s["tau"]["hip_l"] + s["tau"]["hip_r"], 1.0 / C.IO_HZ)
        elif st == RUN:
            self.odo[0] += C.WHEEL_R * (0.5 * (s["dwhl"][0] + s["dwhl"][1]) + s["w"][1]) / C.IO_HZ
            self.odo[1] += C.WHEEL_R * (s["dwhl"][1] - s["dwhl"][0]) / C.WHEEL_TRACK / C.IO_HZ
            self.heading += (
                s["w"][2] / C.IO_HZ
            )  # run.py --yaw-hold: from the gyro, not the wheels (they slip unevenly at speed)
            self.dw_avg = [a + C.AIR_W_LP * (w - a) for a, w in zip(self.dw_avg, s["dwhl"])]
            self.v_hist.append(self.jkey_speed())
            self.dw2 = [0.5 * (w + q) for w, q in zip(s["dwhl"], self.dw_prev or s["dwhl"])]
            self.dw_prev = list(s["dwhl"])
            if self.jump_ph == 0 and not self.air and s["g"] is not None:
                p = math.atan2(s["g"][0], -s["g"][2])
                self.pitch_lp = p if self.pitch_lp is None else self.pitch_lp + C.AIR_PITCH_LP * (p - self.pitch_lp)
                self.pitch_off = p - self.pitch_lp
            if self.lqr is not None:
                self.drive_command()
                self.tau = self.lqr.step(s["g"], s["w"], s["dwhl"], self.cmd, 1.0 / C.IO_HZ)
                self.hip_t = [spec.HIP_STAND + self.lqr.dh, spec.HIP_STAND + self.lqr.dh]
                # a0 = wheel sweep excitation, a1 = hip sweep excitation (in action units)
                self.act = [
                    self.lqr.d / spec.TPK_W,
                    self.lqr.dh / spec.HIP_SCALE,
                    self.tau[0] / spec.TPK_W,
                    self.tau[1] / spec.TPK_W,
                ]
                if not all(math.isfinite(x) for x in self.tau):
                    self.trip("LQR output not finite")
                elif self.lqr.fault:
                    self.trip(self.lqr.fault)
            elif (self.n_tick - self.run_tick0) % self.policy_every == 0:
                self.drive_command()
                t0 = time.perf_counter()
                if self.pos and not self.air:
                    od = spec.odometry_1(s["whlu"], s["g"])
                    self.pos_ref, self.pos_err = spec.pos_step_1(
                        self.pos_ref,
                        [od[0] - self.odo0[0], od[1] - self.odo0[1]],
                        self.cmd[0],
                        self.cmd[1],
                        self.policy_every / C.IO_HZ,
                    )
                    if self.stop_anchor:
                        if self.cmd[0] != 0.0:
                            self.stop_arm = True
                        elif (
                            self.stop_arm
                            and abs(self.jkey_speed()) < C.STOP_V
                            and self.jump_ph == 0
                            and self.jkey_ph != 2
                        ):
                            if abs(self.pos_err[0]) > C.STOP_ERR:
                                self.note("stopped %.2f m %s where the command stopped: it stays here" % (
                                    abs(self.pos_err[0]), "past" if self.pos_err[0] < 0 else "short of"))
                            self.pos_ref[0], self.pos_err[0], self.stop_arm = (
                                self.pos_ref[0] - self.pos_err[0],
                                0.0,
                                False,
                            )
                    if self.auto_trim:
                        self.pitch_trim = spec.trim_step_1(
                            self.pitch_trim, self.pos_err[0], self.cmd[0], self.cmd[1], self.policy_every / C.IO_HZ
                        )
                g = s["g"]
                if self.pitch_trim:  # the robot balances at another pitch than the model the policy learned on
                    ct, sn = math.cos(self.pitch_trim), math.sin(self.pitch_trim)
                    g = [g[0] * ct + g[2] * sn, g[1], g[2] * ct - g[0] * sn]
                dw = self.dw2 if self.whl_mean2 else s["dwhl"]
                if self.v_amax:
                    self.vf, dw = spec.vfollow_step_1(self.vf, dw, s["w"][1], self.policy_every / C.IO_HZ, self.v_amax)
                o = spec.obs_list(g, s["w"], s["hip"], s["dhip"], dw, self.cmd, self.act,
                                  pos=self.pos_err if self.pos else None)
                a = self.policy(o).tolist()
                self.pol_ms = (time.perf_counter() - t0) * 1e3
                if not all(math.isfinite(x) for x in a):
                    self.trip("policy output not finite")
                else:
                    self.act, self.hip_t, self.tau = spec.command_list(a)
                    if self.hip_scale != 1.0:
                        self.hip_t = [spec.HIP_STAND + self.hip_scale * (x - spec.HIP_STAND) for x in self.hip_t]
            else:
                self.drive_command()
            self.hip_ff, self.hip_kp, self.hip_kd = [0.0, 0.0], spec.HIP_KP, spec.HIP_KV
            if not (self.state == RUN and now < self.thrust_until):
                self.jump_ph = 0
            if self.lqr is None and self.state == RUN and now < self.thrust_until:
                # Use the commanded height trajectory and its derivative during
                # thrust to avoid feeding gyro vibration into hip velocity targets.
                if self.jump_ph in (2, 3, 4, 5, 6):
                    self.jump_flight(now, s)        # may move the height command: before the target is taken from it
                q = self.hip_of(self.cmd[2])
                w = (q - self.hip_of(self.h_prev)) * C.IO_HZ
                self.hip_t, self.hip_ff = [q, q], [min(max(w, -C.THRUST_FF_MAX), C.THRUST_FF_MAX)] * 2
                if self.jump_ph == 1:
                    # the push of a jump: the drives' own spring to the target (kp x error: at their torque limit while
                    # far, zero at the target) with almost no damping; near the target the normal kp / kd again, which
                    # brakes the legs against the rising body = lifts the wheels
                    if min(s["hip"]) <= q + C.JUMP_NEAR or now - self.jump_t0 > C.JUMP_PUSH_MAX:
                        self.jump_ph, self.jump_t2 = 2, now
                        self.jump_T = 2.0 * C.JUMP_V_K * max(abs(s["dhip"][0]), abs(s["dhip"][1])) / 9.81
                        self.note("push over after %.0f ms, hip speed %.1f rad/s" % (
                            1000 * (now - self.jump_t0), max(abs(s["dhip"][0]), abs(s["dhip"][1]))))
                    else:
                        self.hip_ff, self.hip_kp, self.hip_kd = [0.0, 0.0], self.jump_kp, C.JUMP_KD
                elif self.jump_ph in (3, 4):
                    self.hip_kp, self.hip_kd = C.JUMP_AIR_KP, C.JUMP_AIR_KD
                elif self.jump_ph == 5:
                    self.hip_kp, self.hip_kd = C.JUMP_LAND_KP, C.JUMP_LAND_KD
            if self.state == RUN:
                tw = self.tau
                if self.fric is not None and self.lqr is None:     # the LQR has its own (lqr.py)
                    self.fric_uf, c = spec.fric_step_1(self.fric_uf, 0.5 * (tw[0] + tw[1]), 1.0 / C.IO_HZ, *self.fric)
                    if self.fric_w:
                        self.fric_m, cc = spec.fric_turn_1(
                            self.fric_m, c, s["dwhl"], 1.0 / C.IO_HZ, self.fric[0], *self.fric_w
                        )
                        tw = [tw[0] + cc[0], tw[1] + cc[1]]
                    else:
                        tw = [tw[0] + c, tw[1] + c]
                if self.lqr is None and self.air_on and (self.air or now < self.air_until):
                    tw = self.air_rule(s, now, tw)
                if self.jump_ph in (1, 2) and C.JUMP_WHEELS_OFF:
                    # nothing from the balance; while the wheels carry, a small steady torque against the nose-down turn
                    # the robot leaves the ground with (through the ground it acts on the body with height / radius)
                    ff = 0.0 if self.air else C.JUMP_PUSH_TAU + self.push_tau
                    tw = [ff, ff]
                self.tau_sent = tw
                for i, n in enumerate(("hip_l", "hip_r")):
                    self.mit(
                        n, self.hip_t[i], self.hip_ff[i] if self.lqr is None else 0.0, self.hip_kp, self.hip_kd, 0.0
                    )
                for i, n in enumerate(("wheel_l", "wheel_r")):
                    self.mit(
                        n, 0.0, 0.0, 0.0, 0.0, spec.wheel_cap_1(tw[i], self.dw2[i] if self.late_ok else s["dwhl"][i])
                    )
        if self.state == DAMP:
            if now - self.t_state < C.DAMP_S:
                for n in ("hip_l", "hip_r"):
                    self.mit(n, 0.0, 0.0, 0.0, C.DAMP_KD_HIP, 0.0)
                for n in ("wheel_l", "wheel_r"):
                    self.mit(n, 0.0, 0.0, 0.0, 0.0 if self.damp_coast else C.DAMP_KD_WHEEL, 0.0)
            else:
                self.shutdown()
                self.set_state(IDLE, "motors off")
                if self.stop_reason:
                    self.finished = True
        if self.log is not None:
            self.log.write(self.row(now, s, late))
        self.n_tick += 1

    def row(self, now, s, late):
        g = s["g"] if s["g"] is not None else (math.nan,) * 3
        w = s["w"] if s["w"] is not None else (math.nan,) * 3
        ms = [self.mot[n] for n in NAMES]
        return (
            [
                now,
                CODE[self.state],
                late,
                self.pol_ms,
                *g,
                *w,
                min(s["imu_age"], 9.0),
                *s["hip"],
                *s["dhip"],
                *s["dwhl"],
            ]
            + [s["tau"][n] for n in NAMES]
            + [min(s["age"][n], 9.0) for n in NAMES]
            + [m.state if m.state is not None else -1 for m in ms]
            + [m.t_mos for m in ms]
            + [m.t_rotor for m in ms]
            + self.cmd
            + self.act
            + self.hip_t
            + (self.tau_sent if self.state == RUN else self.tau)
            + s["whl"]
            + s["dwrep"]
            + self.pos_err
            + [1.0 if self.air else 0.0, self.hip_kp, float(self.jump_ph)]
            + list(s.get("acc") or (math.nan,) * 3)
        )  # tauw_* = wheel torque as sent (with the friction compensation); a2 / a3 = the policy's


def run_loop(ctl, sleep_until, t_end=None, on_tick=None):
    """Fixed-rate loop: tick at t0 + k / IO_HZ; `late` = how far behind schedule a tick starts.
    Python's cyclic GC is off inside the loop and runs only in IDLE (once a second): on the K1 a generation-1
    collection took 16-24 ms = a missed tick and a stale-feedback trip. Reference counting still frees everything
    that is not in a cycle; ctl.gc_found counts what the IDLE collections found."""
    period = 1.0 / C.IO_HZ
    t_next = ctl.clock()
    was = gc.isenabled()
    gc.disable()
    try:
        while not ctl.finished:
            t_next += period
            sleep_until(t_next)
            late = ctl.clock() - t_next
            if late > 0.1:
                t_next = ctl.clock()
            ctl.tick(late)
            if on_tick is not None:
                on_tick(ctl)
            if ctl.state == IDLE and ctl.n_tick % C.IO_HZ == 0:
                ctl.gc_found += gc.collect()
            if t_end is not None and ctl.clock() >= t_end:
                break
    finally:
        if was:
            gc.enable()
