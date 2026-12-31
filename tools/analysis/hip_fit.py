"""Hip response of the standing robot from a run with `run.py --lqr GAINS --lqr-hip-sweep MRAD:SECS,...`:
    python3 tools/analysis/hip_fit.py logs/run-....f32 [more logs]
The LQR balances with the wheels; both hip targets get the same sine sweep (column a1, in action units). Per sweep and
frequency band, with the sweep as the reference: hip angle / hip target (gain, phase, and the delay a pure lag of that
phase would be) for each hip, the drives' reported torque per rad of target, and what the sweep did to the balance.
Next to it: the hip servo of the model (src/microchick/policy/spec.py HIP_KP / HIP_KV on the inertia that fits, no
friction)."""

import ast
import json
import math
import sys

import numpy as np

HIP_SCALE = 0.5
BANDS = [(0.5, 1), (1, 2), (2, 3), (3, 4.5), (4.5, 6), (6, 8), (8, 10), (10, 13), (13, 16), (16, 20)]


def sweeps(meta, L, CI):
    """-> [(amp rad, t (s from RUN), rows of the log)] for each sweep of the run."""
    e = meta["lqr_hip_sweep"]
    run = np.flatnonzero(L[:, CI("state")] == 2)
    assert len(run), "no RUN in this log"
    R = L[run[0]:run[-1] + 1]
    R = R[R[:, CI("state")] == 2]
    t = np.arange(len(R)) * 0.005
    out, t0 = [], e["t0"]
    for amp, secs in e["sweeps"]:
        m = (t >= t0) & (t < t0 + secs)
        if m.sum() > 0.9 * secs / 0.005:
            out.append((amp, t[m] - t0, R[m], secs))
        t0 += secs + e["gap"]
    return e, out


def response(x, y, t, f_of_t, lo, hi):
    """complex y / x in the part of the sweep where its frequency is within lo..hi (least squares on the sweep's own
    sine / cosine there would need its phase; the cross spectrum with x as the reference does the same)."""
    m = (f_of_t >= lo) & (f_of_t < hi)
    if m.sum() < 60:
        return None
    w = np.hanning(m.sum())
    X, Y = np.fft.rfft((x[m] - x[m].mean()) * w), np.fft.rfft((y[m] - y[m].mean()) * w)
    f = np.fft.rfftfreq(m.sum(), 0.005)
    k = (f >= lo) & (f < hi)
    if not k.any() or (np.abs(X[k]) ** 2).sum() == 0:
        return None
    H = (np.conj(X[k]) * Y[k]).sum() / (np.abs(X[k]) ** 2).sum()
    coh = np.abs((np.conj(X[k]) * Y[k]).sum()) ** 2 / ((np.abs(X[k]) ** 2).sum() * (np.abs(Y[k]) ** 2).sum() + 1e-30)
    return H, coh, math.sqrt(lo * hi)


def table(meta, L, cols, label=""):
    CI = cols.index
    e, sw = sweeps(meta, L, CI)
    rows = {}
    for amp, t, R, secs in sw:
        k = math.log(e["f1"] / e["f0"]) / secs
        f_t = e["f0"] * np.exp(k * t)
        x = R[:, CI("a1")] * HIP_SCALE
        pitch = np.degrees(np.arctan2(R[:, CI("g0")], -R[:, CI("g2")]))
        load = -(R[:, CI("tau_hip_l")] + R[:, CI("tau_hip_r")])
        print(
            "== %s sweep +-%.0f mrad, %.0f s: pitch %.1f..%.1f deg, hip load %.2f..%.2f N m (both hips), "
            "wheel speed max %.1f rad/s"
            % (
                label,
                1000 * amp,
                secs,
                pitch.min(),
                pitch.max(),
                load.min(),
                load.max(),
                np.abs(R[:, [CI("dwhl_l"), CI("dwhl_r")]]).max(),
            )
        )
        print(
            "   band Hz    target mrad | hip_l: gain  phase  delay ms  coh | hip_r: gain  phase  delay ms  coh | "
            "torque N m per rad l / r | pitch rate deg/s rms | load min"
        )
        for lo, hi in BANDS:
            m = (f_t >= lo) & (f_t < hi)
            out = []
            for s in "lr":
                r = response(x, R[:, CI("hip_" + s)], t, f_t, lo, hi)
                out.append(r)
            if out[0] is None:
                continue
            tq = [response(x, -R[:, CI("tau_hip_" + s)], t, f_t, lo, hi) for s in "lr"]
            fc = out[0][2]
            def cell(r):
                return "%5.2f %6.0f %8.1f %5.2f" % (
                    abs(r[0]),
                    math.degrees(np.angle(r[0])),
                    -1000 * np.angle(r[0]) / (2 * math.pi * fc),
                    r[1],
                )

            print(
                "   %4.1f-%-4.1f   %6.1f      |       %s |       %s |   %5.1f / %5.1f          | %5.1f               "
                " | %.2f"
                % (
                    lo,
                    hi,
                    1000 * np.abs(x[m]).max(),
                    cell(out[0]),
                    cell(out[1]),
                    abs(tq[0][0]),
                    abs(tq[1][0]),
                    np.degrees(R[m, CI("w1")]).std(),
                    load[m].min(),
                )
            )
            rows[(round(1000 * amp), lo, hi)] = (out[0][0], out[1][0])
    return rows


def main(argv):
    for path in argv:
        meta = json.load(open(path[:-4] + ".json"))
        cols = meta["columns"] if isinstance(meta["columns"], list) else ast.literal_eval(meta["columns"])
        L = np.fromfile(path, np.float32).reshape(-1, len(cols)).astype(float)
        table(meta, L, cols, label=path.split("run-")[-1][:-4])


if __name__ == "__main__":
    main(sys.argv[1:])
