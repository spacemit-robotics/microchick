"""Wheel actuation on the bench, one wheel at a time, hips off: what a wheel torque command really does.
  wheel_step.py air  [TAU 0.03]            wheels in the air (robot propped or held up). Torque step TAU for 60 ms,
        coast 0.2 s, brake; 4 times, forward / backward in turn. -> dead time from the command to the wheel moving,
        wheel acceleration per N m (free model wheel: 1 / 3.55e-5 = 28170), reported / commanded torque and its rise
        time, friction while coasting.
  wheel_step.py grip [TMAX 0.30] [MASS 1.14]   robot on its wheels on the surface to test, crouched (the hips are
        off), body held by hand so that it can neither roll nor tip. The torque rises by 0.08 N m / s until the wheel
        turns (> 2 rad/s) = break-away torque -> grip force and friction coefficient with half of MASS (kg) on the
        wheel; 3 times, forward / backward in turn.
  wheel_step.py hip  [STEP 0.05] [KP 30] [KD 0.8]   body resting on a support (or held firmly), both legs free in
        the air. One hip at a time: slow ramp to the stand angle, then the target jumps by +STEP / back / -STEP / back
        (rad), 3 times, 0.3 s each, with the gains RUN uses; ends damped. -> dead time, the inertia and the damping
        the response really shows (kd as set = KD when the drive is ideal), overshoot, ringing, and how the reported
        torque follows the MIT law.
Every tick (500 Hz) goes to state/calib-logs/wheel-step-<mode>-<time>.csv. Only the wheel under test is enabled;
it stops when the wheel passes 120 rad/s (air) / 15 rad/s (grip), a hip passes 25 rad/s or is 0.35 rad off its target,
or the motor leaves the enabled state; every exit path disables all motors. Model frame everywhere (calib sign
applied): forward = positive.
Use these measurements to estimate actuator lag and wheel slip."""
import os
import signal
import sys
import time



import numpy as np

PERIOD = 0.002
KD_BRAKE = 0.005                 # N m s / rad: 0.25 N m at 50 rad/s
J_MODEL = 3.55e-5                # wheel + rotor about the axle in the model, kg m2
R_WHEEL = 0.0325
RAMP = 0.08                      # N m / s
V_MOVE = 2.0                     # rad/s: the wheel has broken away
COLS = ("t_send", "t_fb", "phase", "tau_cmd", "tau_fb", "dq", "state")
PHASES = {"rest": 0, "step": 1, "coast": 2, "brake": 3, "ramp": 4}
HCOLS = ("t_send", "t_fb", "phase", "q_t", "q", "dq", "tau_fb", "state")       # hip mode, model frame
HPH = {"ramp": 0, "hold": 1, "damp": 2}
HIP_V_ABORT = 25.0               # rad/s
HIP_FOLLOW = 0.35                # rad between the hip and its target (= config.HOLD_FOLLOW_TRIP)
HIP_GRACE = 0.3                  # s before the follow check counts
HIP_DAMP_KD, HIP_DAMP_S = 1.0, 0.5


class Stop(Exception):
    pass


def _tick(bus, m, sign, kd, tau, phase, rows, clock, sleep, k, t0, v_abort):
    t_send = clock()
    bus.mit(m, 0.0, 0.0, 0.0, kd, sign * tau)
    sleep(max(0.0, t0 + (k + 1) * PERIOD - clock()))
    bus.poll()
    rows.append((t_send, m.stamp if m.stamp is not None else float("nan"), PHASES[phase], tau, sign * m.tau,
                 sign * m.dq, m.state if m.state is not None else -1))
    if clock() - t0 > 0.1 and m.state != 1:
        raise Stop("%s left the enabled state (%s)" % (m.name, m.state))
    if abs(m.dq) > v_abort and phase != "brake":
        raise Stop("%s at %.0f rad/s (limit %.0f)" % (m.name, sign * m.dq, v_abort))


def _phase(bus, m, sign, kd, tau_fn, secs, phase, rows, clock, sleep, v_abort, until=None):
    t0, k = clock(), 0
    while clock() - t0 < secs:
        _tick(bus, m, sign, kd, tau_fn(clock() - t0), phase, rows, clock, sleep, k, t0, v_abort)
        k += 1
        if until is not None and until(rows):
            return True
    return False


def _brake(bus, m, sign, rows, clock, sleep):
    _phase(bus, m, sign, KD_BRAKE, lambda t: 0.0, 0.5, "brake", rows, clock, sleep, 1e9)


def step_run(bus, m, sign, tau, clock=time.monotonic, sleep=time.sleep, t_on=0.06, t_coast=0.2, v_abort=120.0):
    """One torque step with the wheel in the air -> rows (COLS)."""
    rows = []
    try:
        _phase(bus, m, sign, 0.0, lambda t: 0.0, 0.1, "rest", rows, clock, sleep, v_abort)
        _phase(bus, m, sign, 0.0, lambda t: tau, t_on, "step", rows, clock, sleep, v_abort)
        _phase(bus, m, sign, 0.0, lambda t: 0.0, t_coast, "coast", rows, clock, sleep, v_abort)
    finally:
        _brake(bus, m, sign, rows, clock, sleep)
    return np.array(rows, float)


def ramp_run(bus, m, sign, direction, tmax, clock=time.monotonic, sleep=time.sleep, v_abort=15.0):
    """Torque ramp on the loaded wheel until it turns -> rows (COLS)."""
    rows = []

    def moved(r):
        return len(r) >= 3 and all(abs(x[5]) > V_MOVE for x in r[-3:])
    try:
        _phase(bus, m, sign, 0.0, lambda t: 0.0, 0.2, "rest", rows, clock, sleep, v_abort)
        _phase(bus, m, sign, 0.0, lambda t: direction * min(RAMP * t, tmax), tmax / RAMP + 0.3, "ramp", rows, clock,
               sleep, v_abort, until=moved)
    finally:
        _brake(bus, m, sign, rows, clock, sleep)
    return rows and np.array(rows, float)


def hip_run(bus, m, sign, off, q_stand, step, kp, kd, clock=time.monotonic, sleep=time.sleep, reps=3, t_hold=0.3,
            t_ramp=1.0):
    """One hip, legs in the air: ramp from where it is to q_stand, then targets +step / 0 / -step / 0 around it,
    reps times, t_hold each; ends damped. Model frame (q_model = sign * q_motor + off). -> rows (HCOLS)."""
    rows = []
    t_start = clock()

    def run(q_fn, kp_, kd_, secs, phase, follow):
        t0, k = clock(), 0
        while clock() - t0 < secs:
            q_t = q_fn(clock() - t0)
            t_send = clock()
            bus.mit(m, sign * (q_t - off), 0.0, kp_, kd_, 0.0)
            sleep(max(0.0, t0 + (k + 1) * PERIOD - clock()))
            bus.poll()
            q = sign * m.q + off
            rows.append((t_send, m.stamp if m.stamp is not None else float("nan"), HPH[phase], q_t, q, sign * m.dq,
                         sign * m.tau, m.state if m.state is not None else -1))
            k += 1
            if phase == "damp":
                continue
            if clock() - t_start > 0.1 and m.state != 1:
                raise Stop("%s left the enabled state (%s)" % (m.name, m.state))
            if abs(m.dq) > HIP_V_ABORT:
                raise Stop("%s at %.0f rad/s (limit %.0f)" % (m.name, sign * m.dq, HIP_V_ABORT))
            if follow and clock() - t_start > HIP_GRACE and abs(q - q_t) > HIP_FOLLOW:
                raise Stop("%s is %.2f rad off its target" % (m.name, q - q_t))

    q0 = sign * m.q + off
    try:
        run(lambda t: q0 + (q_stand - q0) * min(1.0, t / t_ramp), kp, kd, t_ramp + 0.4, "ramp", True)
        for _ in range(reps):
            for d in (step, 0.0, -step, 0.0):
                run(lambda t, d=d: q_stand + d, kp, kd, t_hold, "hold", True)
    finally:
        try:
            run(lambda t: q_stand, 0.0, HIP_DAMP_KD, HIP_DAMP_S, "damp", False)
        except Exception:
            pass
    return np.array(rows, float)


def _step2(t, w, z):
    """Unit step response of a second-order system (natural frequency w rad/s, damping ratio z != 1), t >= 0."""
    if z < 1.0:
        wd = w * np.sqrt(1.0 - z * z)
        return 1.0 - np.exp(-z * w * t) * (np.cos(wd * t) + z * w / wd * np.sin(wd * t))
    r = np.sqrt(z * z - 1.0)
    s1, s2 = -w * (z - r), -w * (z + r)
    return 1.0 - (s2 * np.exp(s1 * t) - s1 * np.exp(s2 * t)) / (s2 - s1)


def analyse_hip(R, kp, kd):
    """Every target jump of a hip_run, fitted with dead time + second order: q - q_before = A * jump * s(t - t_dead).
    The motor's law J q'' = kp (q_t - q) - kd q' gives w2 = kp / J and 2 z w = kd / J, so with an ideal drive the fit
    returns the damping applied (2 z kp / w = kd) and, below ~1.5x critical damping, the leg's inertia (kp / w2).
    A drive whose torque / speed loop lags rings instead (a late kd term acts as stiffness): then overshoot, ringing
    frequency and damping ratio describe it, and the lag itself is fitted offline from the CSV with the simulated
    drive (fakehw tau_lp / vel_lp).
    Also the overshoot read straight from the samples and the reported torque against the law computed from the
    reported angle and speed (gain and lag, least squares; at 500 Hz a torque peak shorter than ~4 ms is seen only in
    part, so with an ideal, strongly damped drive the gain reads low). -> dict of medians over the jumps + "jumps"
    (list)."""
    ph, ts, tf, qt, q, dq, tfb = R[:, 2], R[:, 0], R[:, 1], R[:, 3], R[:, 4], R[:, 5], R[:, 6]
    hold = np.where(ph == HPH["hold"])[0]
    jumps = [i for i in hold if i > 0 and abs(qt[i] - qt[i - 1]) > 1e-6 and ph[i - 1] != HPH["damp"]]
    jumps = [i for i in jumps if ph[i - 1] == HPH["hold"] or abs(qt[i] - qt[i - 1]) > 1e-3]
    out = []
    zs = np.r_[np.geomspace(0.03, 0.97, 36), np.geomspace(1.03, 5.0, 16)]
    ws = np.geomspace(15.0, 700.0, 56)
    for n, i0 in enumerate(jumps):
        i1 = jumps[n + 1] if n + 1 < len(jumps) else hold[-1] + 1
        jump = qt[i0] - qt[i0 - 1]
        qb = q[max(0, i0 - 10):i0].mean()
        t = tf[i0:i1] - ts[i0]
        y = (q[i0:i1] - qb) / jump
        best = None
        for td in np.arange(0.0, 0.0145, 0.0005):
            tt = np.clip(t - td, 0.0, None)
            for z in zs:
                X = np.where(t[None, :] > td, _step2(tt[None, :], ws[:, None], z), 0.0)
                xx = (X * X).sum(1)
                A = (X @ y) / np.maximum(xx, 1e-12)
                e = ((y[None, :] - A[:, None] * X) ** 2).sum(1)
                k = int(np.argmin(e))
                if best is None or e[k] < best[0]:
                    best = (float(e[k]), td, float(ws[k]), float(z), float(A[k]))
        e, td, w, z, A = best
        fin = float(np.median(y[int(len(y) * 0.8):]))
        # far above critical damping the response is one slow pole kp / kd: the inertia cannot be read from it
        r = dict(
            jump=float(jump),
            dead_ms=td * 1e3,
            wn=w,
            zeta=z,
            amp=A,
            j_eff=kp / w**2 if z < 1.5 else float("nan"),
            kd_eff=2 * z * kp / w,
            overshoot=float(y.max() / fin - 1.0) if fin > 0.2 else float("nan"),
            ring_hz=float(w * np.sqrt(1 - z * z) / 2 / np.pi) if z < 1 else float("nan"),
            rms=float(np.sqrt(e / len(y))),
        )
        out.append(r)
    res = {k: float(np.nanmedian([r[k] for r in out])) if np.isfinite([r[k] for r in out]).any() else float("nan")
           for k in ("dead_ms", "wn", "zeta", "amp", "j_eff", "kd_eff", "overshoot", "ring_hz", "rms")} if out else {}
    res["jumps"] = out
    if len(hold) > 50:                               # reported torque = g * law(t - d)
        # a feedback frame answers a command frame with the state from before that command took effect: the law it can
        # show is the one of the previous target
        law = kp * (qt[hold - 1] - q[hold]) - kd * dq[hold]
        th = tf[hold]
        best = None
        for d in np.arange(-0.004, 0.0165, 0.0005):
            x = np.interp(th - d, th, law)
            g = float(x @ tfb[hold]) / max(float(x @ x), 1e-12)
            e = float(((tfb[hold] - g * x) ** 2).sum())
            if best is None or e < best[0]:
                best = (e, d, g)
        res["tau_lag_ms"], res["tau_gain"] = best[1] * 1e3, best[2]
        res["tau_rms"] = float(np.sqrt(np.mean(tfb[hold] ** 2)))
    return res


def analyse_step(R):
    """Fit of the speed during the step with a dead time and one time constant (a wheel with speed-proportional
    friction): dv = A * (1 - exp(-(t - t_dead) / T)). -> dead time (ms), first acceleration A / T per N m, T (ms),
    reported / commanded torque and the rise time of the report (ms), coast deceleration (rad/s2) at its mean speed.
    Times run from the command being sent to the feedback frame being read, i.e. what the control loop lives with."""
    ph, ts, tf, cmd, tfb, dq = R[:, 2], R[:, 0], R[:, 1], R[:, 3], R[:, 4], R[:, 5]
    st = np.where(ph == PHASES["step"])[0]
    i0, i1 = st[0], st[-1]
    tau = cmd[i0]
    d = np.sign(tau)
    dq0 = dq[max(0, i0 - 10):i0].mean()
    t = tf[i0:i1 + 1] - ts[i0]
    dv = (dq[i0:i1 + 1] - dq0) * d
    out = dict(tau=float(tau), dead_ms=float("nan"), acc_per_nm=float("nan"), t_const_ms=float("nan"))
    if dv.max() > 1.0:
        best = None
        for td in np.arange(-0.002, 0.030, 0.00025):
            for T in np.geomspace(0.01, 2.0, 60):
                x = np.where(t > td, 1.0 - np.exp(-np.clip(t - td, 0.0, None) / T), 0.0)
                xx = float(x @ x)
                if xx < 1e-9:
                    continue
                A = float(x @ dv) / xx
                e = float(((dv - A * x) ** 2).sum())
                if best is None or e < best[0]:
                    best = (e, td, T, A)
        _, td, T, A = best
        out.update(dead_ms=td * 1e3, acc_per_nm=A / T / abs(tau), t_const_ms=T * 1e3)
    w = slice(i0, min(len(R), i1 + 6))
    late = st[int(len(st) * 0.6):]
    plateau = float(np.median(tfb[late]) * d)
    out["tau_ratio"] = plateau / abs(tau)
    up = np.where(tfb[w] * d >= 0.63 * plateau)[0] if plateau > 0 else []
    out["rise_ms"] = float((tf[w][up[0]] - ts[i0]) * 1e3) if len(up) else float("nan")
    co = np.where(ph == PHASES["coast"])[0]
    co = co[(ts[co] - ts[co[0]]) > 0.03]
    if len(co) > 10:
        out["coast_dec"] = float(-np.polyfit(tf[co], dq[co] * d, 1)[0])
        out["coast_v"] = float(np.mean(dq[co] * d))
    return out


def analyse_ramp(R, mass):
    ph, cmd, tfb, dq = R[:, 2], R[:, 3], R[:, 4], R[:, 5]
    rp = np.where(ph == PHASES["ramp"])[0]
    mv = [i for i in rp[2:] if all(abs(dq[i - 2:i + 1]) > V_MOVE)]
    if not mv:
        return dict(broke=False, tau=float(np.abs(cmd[rp]).max()))
    i = mv[0] - 2
    tau = abs(cmd[i])
    n = mass * 9.81 / 2
    return dict(
        broke=True, tau=float(tau), tau_fb=float(abs(tfb[i])), force=float(tau / R_WHEEL), mu=float(tau / R_WHEEL / n)
    )


def main():
    from microchick.control import onethread  # noqa: F401
    from microchick.paths import STATE
    from microchick.calibration import calib as CAL
    from microchick.control import config as C
    from microchick.drivers import dm_motor as dm
    from microchick.drivers import ports
    mode = sys.argv[1] if len(sys.argv) > 1 else ""
    assert mode in ("air", "grip", "hip"), __doc__
    x = float(sys.argv[2]) if len(sys.argv) > 2 else {"air": 0.03, "grip": 0.30, "hip": 0.05}[mode]
    mass = float(sys.argv[3]) if len(sys.argv) > 3 else 1.14
    if mode == "hip":

        from microchick.policy import spec
        kp = float(sys.argv[3]) if len(sys.argv) > 3 else spec.HIP_KP
        kd = float(sys.argv[4]) if len(sys.argv) > 4 else spec.HIP_KV
        assert 0.02 <= x <= 0.10 and 5.0 <= kp <= 40.0 and 0.0 <= kd <= 2.0, "hip: STEP 0.02..0.10, KP 5..40, KD 0..2"
    else:
        assert (0.01 <= x <= 0.06) if mode == "air" else (0.05 <= x <= 0.45), (
            "air: TAU 0.01..0.06, grip: TMAX 0.05..0.45"
        )
    for s in (signal.SIGHUP, signal.SIGTERM):
        signal.signal(s, lambda *a: sys.exit("signal"))
    c = CAL.load(CAL.PATH)
    assert not CAL.missing(c), CAL.missing(c)
    bus = dm.MotorBus(ports.SerialPort(c["ports"]["can"]), [dm.Motor(n, s, m) for n, s, m in C.MOTORS])
    M = {m.name: m for m in bus.motors}
    bus.read_limits()
    out_dir = os.path.join(STATE, "calib-logs")
    os.makedirs(out_dir, exist_ok=True)
    path = os.path.join(out_dir, "wheel-step-%s-%s.csv" % (mode, time.strftime("%Y%m%d-%H%M%S")))
    allrows = []
    try:
        for wi, name in enumerate(("hip_l", "hip_r") if mode == "hip" else ()):
            m, sign, off = M[name], float(c["motors"][name]["sign"]), float(c["motors"][name]["offset"])
            stamp0 = m.stamp
            for _ in range(5):                 # where is the hip now
                bus.refresh(m)
                time.sleep(0.02)
                bus.poll()
            assert m.stamp is not None and m.stamp != stamp0, "%s does not answer" % name
            q0 = sign * m.q + off
            lo, hi = spec.HIP_LO - C.START_HIP_SLACK, spec.HIP_HI + C.START_HIP_SLACK
            assert lo <= q0 <= hi, "%s at %.2f rad, outside %.2f..%.2f: leg pose or calib.json?" % (name, q0, lo, hi)
            print("%s: at %.2f rad, ramp to the stand angle %.2f, then steps of %.3f rad (kp %.0f, kd %.2f)" % (
                name, q0, spec.HIP_STAND, x, kp, kd), flush=True)
            bus.clear_error(m)
            time.sleep(0.02)
            bus.enable(m)
            try:
                R = hip_run(bus, m, sign, off, spec.HIP_STAND, x, kp, kd)
            except Stop as e:
                print("%s: stopped - %s" % (name, e), flush=True)
                raise
            finally:
                bus.disable(m)
                time.sleep(0.05)
            allrows.append(np.c_[np.full(len(R), wi), np.zeros(len(R)), R])
            a = analyse_hip(R, kp, kd)
            print(
                "%s (%d jumps of %.3f rad, kp %.0f / kd %.2f): dead time %.1f ms, overshoot %.0f %%, rings at %s, "
                "damping "
                "ratio of the fitted second order %.2f, damping as applied %.2f N m s/rad (set %.2f; "
                "holds when it does "
                "not ring), settles at %.2f of the jump, fit error %.3f of the jump; "
                "reported torque = %.2f x the MIT law "
                "%.1f ms late, T rotor %s"
                % (
                    name,
                    len(a["jumps"]),
                    x,
                    kp,
                    kd,
                    a["dead_ms"],
                    100 * a["overshoot"],
                    "%.0f Hz" % a["ring_hz"] if np.isfinite(a["ring_hz"]) else "- (no ringing)",
                    a["zeta"],
                    a["kd_eff"],
                    kd,
                    a["amp"],
                    a["rms"],
                    a.get("tau_gain", float("nan")),
                    a.get("tau_lag_ms", float("nan")),
                    m.t_rotor,
                ),
                flush=True,
            )
            time.sleep(0.5)
        for wi, name in enumerate(() if mode == "hip" else ("wheel_l", "wheel_r")):
            m, sign = M[name], float(c["motors"][name]["sign"])
            res = []
            for rep in range(4 if mode == "air" else 3):
                for direction in (1.0, -1.0):
                    bus.clear_error(m)
                    time.sleep(0.02)
                    bus.enable(m)              # frames follow at once: the motor's own comm timeout is 50 ms
                    try:
                        R = (
                            step_run(bus, m, sign, direction * x)
                            if mode == "air"
                            else ramp_run(bus, m, sign, direction, x)
                        )
                    except Stop as e:
                        print("%s: stopped - %s" % (name, e), flush=True)
                        raise
                    finally:
                        bus.disable(m)
                        time.sleep(0.05)
                    allrows.append(np.c_[np.full(len(R), wi), np.full(len(R), rep), R])
                    res.append(analyse_step(R) if mode == "air" else analyse_ramp(R, mass))
                    time.sleep(0.4)
            if mode == "air":
                def med(k):
                    return float(np.nanmedian([r.get(k, np.nan) for r in res]))

                print(
                    "%s (step %.3f N m, %d runs): dead time %.1f ms, "
                    "first acceleration %.0f rad/s2 per N m (free model "
                    "wheel %.0f), speed time constant %.0f ms (model 71), "
                    "reported / commanded torque %.2f after %.1f ms, "
                    "coasting slows by %.0f rad/s2 at %.0f rad/s (= %.4f N m of friction for the model wheel), "
                    "T rotor %s"
                    % (
                        name,
                        x,
                        len(res),
                        med("dead_ms"),
                        med("acc_per_nm"),
                        1 / J_MODEL,
                        med("t_const_ms"),
                        med("tau_ratio"),
                        med("rise_ms"),
                        med("coast_dec"),
                        med("coast_v"),
                        med("coast_dec") * J_MODEL,
                        m.t_rotor,
                    ),
                    flush=True,
                )
            else:
                for r in res:
                    print(
                        "%s: %s"
                        % (
                            name,
                            (
                                "breaks away at %.3f N m (reported %.3f) = %.2f N at the tyre, friction "
                                "coefficient %.2f with %.2f kg on two wheels"
                                % (r["tau"], r["tau_fb"], r["force"], r["mu"], mass)
                            )
                            if r["broke"]
                            else "holds up to %.3f N m" % r["tau"],
                        ),
                        flush=True,
                    )
    finally:
        for m in bus.motors:                   # clear first: a motor in an error state ignores the disable frame
            bus.clear_error(m)
            time.sleep(0.01)
            bus.disable(m)
            time.sleep(0.02)
        getattr(bus.port, "flush", lambda: None)()
        if allrows:
            np.savetxt(path, np.concatenate(allrows), delimiter=",",
                       header=("hip,rep," + ",".join(HCOLS)) if mode == "hip" else ("wheel,rep," + ",".join(COLS)),
                       comments="", fmt="%.6g")
            print("rows:", path)


if __name__ == "__main__":
    main()
