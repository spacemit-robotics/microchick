"""Wheel response of the standing robot from a run with `run.py --lqr GAINS --lqr-sweep AMP:SECS,...`:
    python3 tools/analysis/sweep_fit.py [--all] logs/run-....f32
The LQR balances; a known sine sweep d(t) is added to both wheel torques (logged in column a0). With d as the reference
    H(f) = S_d,y(f) / S_d,tau(f)        y = wheel speed (against the body) or pitch rate, tau = commanded wheel torque
is the response of the robot itself to wheel torque - the controller in the loop does not bias it (it would bias
S_tau,y / S_tau,tau). Printed next to it: the planar model the LQR was designed on (wheels gripping, rigid), and a
wheel turning freely in the air (bench: 25,000 rad/s2 per N m)."""
import json
import math
import sys

import numpy as np

TPK_W = 0.45
PMAX_W = 12.5            # wheel drives: reported angle spans +-PMAX
FREE = 25000.0


def model(P, f, tau_delay=0.0):
    """per-wheel torque -> (wheel speed against the body, pitch rate), rad/s per N m, of the planar model."""
    s = 2j * math.pi * f
    M11 = (P["mb"] + P["mw"]) * P["r"] ** 2 + P["Jw"] + P["Ja"]
    M12 = P["mb"] * P["r"] * P["l"] - P["Ja"]
    M22 = P["mb"] * P["l"] ** 2 + P["Ib"] + P["Ja"]
    b = P["b"]
    A = np.array(
        [
            [M11 * s * s + b * s, M12 * s * s - b * s],
            [M12 * s * s - b * s, M22 * s * s + b * s - P["mb"] * 9.81 * P["l"]],
        ]
    )
    phi, th = np.linalg.solve(A, np.array([2.0, -2.0]))
    d = np.exp(-s * tau_delay)
    return s * (phi - th) * d, s * th * d


def runs(path):
    meta = json.load(open(path[:-4] + ".json"))
    cols = meta["columns"]
    L = np.fromfile(path, dtype=np.float32)
    L = L[:len(L) // len(cols) * len(cols)].reshape(-1, len(cols))
    st = L[:, cols.index("state")]
    edges = np.flatnonzero(np.diff(st) != 0) + 1
    return meta, cols, [L[sg] for sg in np.split(np.arange(len(L)), edges) if int(st[sg[0]]) == 2]


def frf(d, tau, ys, n=256, dt=0.005):
    """-> f, [H_y], coherence of d with tau, coherence of d with each y, share of d power per bin"""
    win = np.hanning(n)
    acc = None
    for a in range(0, len(d) - n + 1, n // 4):
        q = slice(a, a + n)
        D = np.fft.rfft((d[q] - d[q].mean()) * win)
        if np.abs(D).sum() == 0.0:
            continue
        T = np.fft.rfft((tau[q] - tau[q].mean()) * win)
        Y = [np.fft.rfft((y[q] - y[q].mean()) * win) for y in ys]
        cur = (
            [np.abs(D) ** 2, np.conj(D) * T, np.abs(T) ** 2] + [np.conj(D) * y for y in Y] + [np.abs(y) ** 2 for y in Y]
        )
        acc = cur if acc is None else [x + y for x, y in zip(acc, cur)]
    f = np.fft.rfftfreq(n, dt)
    Sdd, Sdt, Stt = acc[0], acc[1], acc[2]
    k = len(ys)
    H = [acc[3 + i] / Sdt for i in range(k)]
    coh = [np.abs(acc[3 + i]) ** 2 / (Sdd * acc[3 + k + i] + 1e-30) for i in range(k)]
    return f, H, np.abs(Sdt) ** 2 / (Sdd * Stt + 1e-30), coh, Sdd / Sdd.sum()


def sweeps(run, cols):
    """split a RUN segment into its sweeps: stretches where the excitation (a0) is not zero."""
    d = run[:, cols.index("a0")] * TPK_W
    on = np.abs(d) > 0
    idx = np.flatnonzero(on)
    if len(idx) == 0:
        return []
    cuts = np.flatnonzero(np.diff(idx) > 100)                 # a gap of > 0.5 s between sweeps
    return [(g[0], g[-1] + 1) for g in np.split(idx, cuts + 1)]


SHOW = (2.3, 3.1, 4.7, 6.2, 7.8, 10.2, 12.5, 14.8, 17.2, 20.3, 23.4, 27.3, 31.2, 35.2)      # Hz, the short table


def analyse(path, show=True, fmin=2.0, fmax=40.0, full=False):
    meta, cols, R = runs(path)
    CI = cols.index
    P = meta["lqr"]["model"]
    out = []
    for run in R:
        for a, b in sweeps(run, cols):
            h = run[a:b]
            d = h[:, CI("a0")] * TPK_W
            tau = (h[:, CI("tauw_l")] + h[:, CI("tauw_r")]) / 2
            w = (h[:, CI("dwhl_l")] + h[:, CI("dwhl_r")]) / 2
            pitch = np.degrees(np.arctan2(h[:, CI("g0")], -h[:, CI("g2")]))
            f, (Hw, Hg), coh_t, (coh_w, coh_g), share = frf(d, tau, [w, h[:, CI("w1")]])
            ang = None
            if "whl_l" in cols:  # speed from the reported wheel angle, to check the reported speed
                x = 2 * math.pi * np.fft.rfftfreq(256, 0.005) * 0.005
                lost = np.where(
                    x > 0, np.sin(x) / np.where(x > 0, x, 1.0), 1.0
                )  # what a central difference over 2 ticks loses
                ang = []
                for sd in "lr":
                    raw = h[:, CI("whl_" + sd)].astype(float)
                    q = np.unwrap(raw, period=2 * PMAX_W)
                    wq = np.r_[0.0, (q[2:] - q[:-2]) / 0.01, 0.0]
                    rp = h[:, CI(("dwrep_" if "dwrep_l" in cols else "dwhl_") + sd)]
                    _, (Hq, Hr), _, (coh_q, _), _ = frf(d, tau, [wq, rp])
                    ang.append(
                        dict(
                            H=Hq / lost,
                            Hrep=Hr,
                            coh=coh_q,
                            span=float(np.ptp(q)),
                            rms=float(wq.std()),
                            rep_rms=float(rp.std()),
                            stuck=float(np.mean(np.abs(raw) > PMAX_W - 0.01)),
                            lo=float(raw.min()),
                            hi=float(raw.max()),
                        )
                    )
            rows = []
            for i in range(1, len(f)):
                if fmin <= f[i] <= fmax and share[i] > 2e-3:
                    mw_, mg_ = model(P, f[i])
                    rows.append(
                        (
                            f[i],
                            abs(Hw[i]),
                            math.degrees(np.angle(Hw[i])),
                            coh_w[i],
                            abs(mw_),
                            math.degrees(np.angle(mw_)),
                            FREE / (2 * math.pi * f[i]),
                            abs(Hg[i]),
                            math.degrees(np.angle(Hg[i])),
                            coh_g[i],
                            abs(mg_),
                            math.degrees(np.angle(mg_)),
                        )
                    )
            out.append(
                dict(
                    amp=float(np.abs(d).max()),
                    secs=(b - a) * 0.005,
                    rows=rows,
                    wheel_rms=float(w.std()),
                    wheel_max=float(np.abs(w).max()),
                    pitch_std=float(pitch.std()),
                    tau_rms=float(tau.std()),
                )
            )
            if show:
                print(
                    "sweep +-%.3f N m, %.0f s: wheel speed rms %.1f / max %.1f rad/s, pitch std %.2f deg, "
                    "torque rms %.3f N m"
                    % (out[-1]["amp"], out[-1]["secs"], w.std(), np.abs(w).max(), pitch.std(), tau.std())
                )
                print(
                    "    Hz | wheel speed per torque: robot (phase, "
                    "coh) | model (phase) | free wheel || pitch rate per torque: robot (phase, coh) | model (phase)"
                )
                if ang:
                    for sd, A in zip(("left", "right"), ang):
                        print(
                            "  %s wheel: angle %.2f..%.2f rad (%.0f %% of the time at the +-%.1f end), "
                            "speed from the angle rms %.1f rad/s, reported rms %.1f"
                            % (sd, A["lo"], A["hi"], 100 * A["stuck"], PMAX_W, A["rms"], A["rep_rms"])
                        )
                    print(
                        "    Hz | left: speed from the angle per torque (phase, "
                        "coh) | reported | reported / from-angle || right: the same"
                    )
                    for i in range(1, len(f)):
                        if (
                            fmin <= f[i] <= fmax
                            and share[i] > 2e-3
                            and (full or min(abs(f[i] - x) for x in SHOW) < 0.2)
                        ):
                            print(
                                "  %5.1f | " % f[i]
                                + " || ".join(
                                    "%6.0f (%+5.0f, %.2f) | %6.0f (%+5.0f) | %.2f (%+4.0f deg)"
                                    % (
                                        abs(A["H"][i]),
                                        math.degrees(np.angle(A["H"][i])),
                                        A["coh"][i],
                                        abs(A["Hrep"][i]),
                                        math.degrees(np.angle(A["Hrep"][i])),
                                        abs(A["Hrep"][i] / A["H"][i]),
                                        math.degrees(np.angle(A["Hrep"][i] / A["H"][i])),
                                    )
                                    for A in ang
                                )
                            )
                    print(
                        "    Hz | wheel speed per torque: robot (phase, "
                        "coh) | model (phase) | free wheel || pitch rate per torque: robot (phase, "
                        "coh) | model (phase)"
                    )
                for r in rows:
                    if not full and min(abs(r[0] - x) for x in SHOW) > 0.2:
                        continue
                    print(
                        "  %5.1f | %6.0f (%+5.0f, %.2f) | %6.0f (%+5.0f) | %5.0f || %6.1f (%+5.0f, "
                        "%.2f) | %6.1f (%+5.0f)"
                        % r
                    )
    return out


if __name__ == "__main__":
    for p in [x for x in sys.argv[1:] if x != "--all"]:
        print("==", p)
        if not analyse(p, full="--all" in sys.argv):
            print("no sweep in this log")
