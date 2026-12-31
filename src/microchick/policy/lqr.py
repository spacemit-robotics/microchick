"""Wheels-only balance controller, hips locked at the stand angle: LQR on the planar model of a body on two wheels.
The LQR baseline runs independently of the neural policy files.
    state  z = [pitch - pitch0 - bias, pitch rate, p, v - v_cmd, previous u]
           v = robot speed from the wheels: r (mean wheel speed + pitch rate) (wheel speed is read against the body),
               followed with at most a_max (m/s2) - a robot cannot accelerate faster than its grip allows, a wheel that
               spins can; so a slipping wheel does not feed itself through the speed / position gains
           p = integral of (v - v_cmd), kept within p_max; the speed error used is kept within v_clip
    u      = -K z   per-wheel torque (N m), clipped to u_max
    yaw    : wheel_l = u - d, wheel_r = u + d, d = PI on (wz_cmd - wz), within d_max
    bias   follows -k_bias * p slowly: a model balance pitch that is off by a degree or two ends as a pitch bias, not as
           a standing offset in position.
What it cannot do, and so refuses / stops on :
    a wheel without ground: the pitch term alone spins it up (60 rad/s within 80 ms at 5 deg of pitch error), and the
        speed estimate drifts while it does. Any wheel above w_trip -> fault, the caller damps the motors.
    a start far from the balance pitch or with the weight in the hand: start_problems() - RUN is taken only within
        start_pitch_max of pitch0 and with the hips carrying the robot (hold() filters their reported torque in HOLD).
Gains come from tools/analysis/lqr_design.py (PC, needs MuJoCo + SciPy) as config/lqr/<build>.json; this file is
plain Python
and runs every I/O tick (200 Hz) on the K1."""
import json
import math

NEED = ("K", "pitch0", "r", "k_bias", "bias_max", "u_max", "k_yaw", "ki_yaw", "d_max", "a_max", "v_clip", "p_max",
        "w_trip", "start_pitch_max", "load_tau_min", "load_tau_free")
LOAD_TC = 0.2            # s, filter on the hip torque in HOLD


def _clip(x, lim):
    return min(max(x, -lim), lim)


def sweep_plan(text, t0=5.0, f0=2.0, f1=40.0, gap=2.0):
    """"0.008:20,0.02:20" -> excitation plan: sine sweeps f0..f1 Hz of amp (N m) over secs, the first t0 s after RUN."""
    sw = [(float(a), float(b)) for a, b in (x.split(":") for x in text.split(","))]
    assert sw and all(0.0 < a <= 0.05 and 5.0 <= b <= 120.0 for a, b in sw), (
        "sweeps: amplitude <= 0.05 N m, 5..120 s each"
    )
    return dict(t0=t0, f0=f0, f1=f1, gap=gap, sweeps=sw)


def excitation(t, e):
    """torque (N m) added to both wheels t s after RUN began: logarithmic sine sweeps, each faded in / out over 0.5 s.
    For tools/analysis/sweep_fit.py: the robot's own response to wheel torque, measured while the LQR keeps it
    standing."""
    t -= e["t0"]
    for amp, secs in e["sweeps"]:
        if t < 0.0:
            return 0.0
        if t < secs:
            k = math.log(e["f1"] / e["f0"]) / secs
            return (
                amp
                * min(1.0, t / 0.5, (secs - t) / 0.5)
                * math.sin(2.0 * math.pi * e["f0"] * (math.exp(k * t) - 1.0) / k)
            )
        t -= secs + e["gap"]
    return 0.0


def hip_sweep_plan(text, t0=5.0, f0=0.5, f1=20.0, gap=3.0, knee=8.0):
    """"10:40,20:40" -> sweeps of both hip targets together: amp (mrad) up to knee Hz, above it amp * (knee / f)^2 - the
    body's up-down acceleration the target asks for stays what it is at the knee (20 mrad, 8 Hz: about 0.4 g)."""
    sw = [(float(a) * 1e-3, float(b)) for a, b in (x.split(":") for x in text.split(","))]
    assert sw and all(0.0 < a <= 0.03 and 10.0 <= b <= 120.0 for a, b in sw), (
        "hip sweeps: amplitude <= 30 mrad, 10..120 s each"
    )
    return dict(t0=t0, f0=f0, f1=f1, gap=gap, knee=knee, sweeps=sw)


def hip_excitation(t, e):
    """rad added to both hip targets t s after RUN began: logarithmic sine sweeps, each faded in / out over 1 s."""
    t -= e["t0"]
    for amp, secs in e["sweeps"]:
        if t < 0.0:
            return 0.0
        if t < secs:
            k = math.log(e["f1"] / e["f0"]) / secs
            kf = e["knee"] / (
                e["f0"] * math.exp(k * t)
            )  # kf * kf, not kf ** 2: the C++ program's value to the last bit
            return (amp * min(1.0, kf * kf) * min(1.0, t / 1.0, (secs - t) / 1.0)
                    * math.sin(2.0 * math.pi * e["f0"] * (math.exp(k * t) - 1.0) / k))
        t -= secs + e["gap"]
    return 0.0


class Lqr:
    def __init__(self, gains):
        self.g = dict(gains)
        missing = [k for k in NEED if k not in self.g]
        assert not missing, "LQR gains lack %s: write the file again (tests/cases/test_lqr.py --fit)" % missing
        self.K = [float(x) for x in self.g["K"]]
        assert len(self.K) == 5, self.K
        self.hip_load = None
        self.excite = None                   # sweep_plan(): identification sweeps on top of the balance torque
        self.hip_excite = None               # hip_sweep_plan(): sweeps of both hip targets about the stand angle
        self.reset()

    @classmethod
    def load(cls, path):
        return cls(json.load(open(path)))

    def reset(self):
        self.p = self.bias = self.u_prev = self.v = self.yaw_i = self.uf = 0.0
        self.fm = [0.0, 0.0]                 # averaged |wheel speed| (fric_w)
        self.pitch = self.v_raw = 0.0
        self.fault = None
        self.n = 0                           # steps since RUN began
        self.d = 0.0                         # excitation in this step (N m per wheel)
        self.dh = 0.0                        # ... and on both hip targets (rad)

    # ------------------------------------------------------------ HOLD: is the robot ready to be let go?
    def hold_reset(self):
        self.hip_load = None

    def hold(self, tau_hips, dt):
        """tau_hips: reported torque of both hips, summed (robot sign: carrying the body is negative)."""
        x = -tau_hips
        self.hip_load = x if self.hip_load is None else self.hip_load + min(1.0, dt / LOAD_TC) * (x - self.hip_load)

    def start_problems(self, grav):
        g, out = self.g, []
        deg = math.degrees
        off = math.atan2(grav[0], -grav[2]) - g["pitch0"]
        if abs(off) > g["start_pitch_max"]:
            out.append(
                "pitch %.1f deg, balance is %.1f: tip it %s to within %.0f deg of that"
                % (
                    deg(off + g["pitch0"]),
                    deg(g["pitch0"]),
                    "nose up" if off > 0 else "nose down",
                    deg(g["start_pitch_max"]),
                )
            )
        if self.hip_load is None or self.hip_load < g["load_tau_min"]:
            out.append(
                "wheels do not carry the weight (hips hold %.2f N m, need %.2f, standing free ~%.2f): "
                "set it down, hands only steady it" % (self.hip_load or 0.0, g["load_tau_min"], g["load_tau_free"])
            )
        return out

    # ------------------------------------------------------------ RUN
    def step(self, grav, w, dwhl, cmd, dt):
        """grav: gravity direction in the body frame, w: body rates (rad/s), dwhl: wheel speeds l / r (rad/s,
        forward +),
        cmd: [vx, wz, ...]. -> [tau_l, tau_r]; self.fault is set when the caller must stop."""
        g, K = self.g, self.K
        wmax = max(abs(dwhl[0]), abs(dwhl[1]))
        if wmax > g["w_trip"] and self.fault is None:
            self.fault = "wheels spinning, %.0f rad/s (limit %.0f): off the ground or no grip" % (wmax, g["w_trip"])
        self.pitch = math.atan2(grav[0], -grav[2])
        dth = w[1]
        self.v_raw = g["r"] * (0.5 * (dwhl[0] + dwhl[1]) + dth)
        self.v += _clip(self.v_raw - self.v, g["a_max"] * dt)
        ev = _clip(self.v - cmd[0], g["v_clip"])
        self.p = _clip(self.p + ev * dt, g["p_max"])
        self.bias = _clip(self.bias - g["k_bias"] * self.p * dt, g["bias_max"])
        th = self.pitch - g["pitch0"] - self.bias
        u = -(K[0] * th + K[1] * dth + K[2] * self.p + K[3] * ev + K[4] * self.u_prev)
        u = _clip(u, g["u_max"])
        self.u_prev = u
        ew = cmd[1] - w[2]
        self.yaw_i = _clip(self.yaw_i + g["ki_yaw"] * ew * dt, g["d_max"])
        d = _clip(g["k_yaw"] * ew + self.yaw_i, g["d_max"])
        self.d = excitation(self.n * dt, self.excite) if self.excite else 0.0
        self.dh = hip_excitation(self.n * dt, self.hip_excite) if self.hip_excite else 0.0
        self.n += 1
        out = [u - d + self.d, u + d + self.d]
        tf = g.get("tau_fric", 0.0)
        if tf:  # Use low-frequency torque to avoid adding high-frequency gain around zero speed.
            self.uf += (u - self.uf) * dt / (1.0 / (2.0 * math.pi * g.get("fric_hz", 2.0)) + dt)
            c = tf * _clip(self.uf / g.get("fric_eps", 0.004), 1.0)
            fw = g.get(
                "fric_w"
            )  # (w0, w1): while a wheel turns, tau_fric * sign(its speed) instead - src/microchick/policy/spec.py
            if fw:                      # fric_turn: the compensation above doubles the loop's peak when the wheels turn
                from microchick.policy import spec
                self.fm, cc = spec.fric_turn_1(self.fm, c, dwhl, dt, tf, fw[0], fw[1])
                out = [out[0] + cc[0], out[1] + cc[1]]
            else:
                out = [out[0] + c, out[1] + c]
        return out
