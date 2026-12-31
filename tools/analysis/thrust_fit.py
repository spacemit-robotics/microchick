"""Hip thrusts of a run with `run.py --policy ... --hip-thrust V,V,...`:   python3 tools/analysis/thrust_fit.py
logs/run-....f32
Per thrust (the height command moving up faster than the normal rate): how fast the hips went, what torque the drives
report, how far they lag, how light the hips get afterwards (their reported torque summed: <= 0 = the legs hang, the
wheels are off the ground), and what it did to the balance."""
import ast
import json
import sys

import numpy as np


def thrusts(L, cols, extra=None, label=""):
    CI = cols.index
    R = L[L[:, CI("state")] == 2]
    h = R[:, CI("h")]
    dh = np.gradient(h, 0.005)
    fast = dh > 0.025
    e = np.flatnonzero(np.diff(np.r_[0, fast.astype(int), 0]))
    pitch = np.degrees(np.arctan2(R[:, CI("g0")], -R[:, CI("g2")]))
    x = 1000 * 0.0325 * (sum(np.unwrap(R[:, CI("whl_" + s)], period=25.0) for s in "lr") / 2 + np.radians(pitch))
    load = -(R[:, CI("tau_hip_l")] + R[:, CI("tau_hip_r")])
    out = []
    for i, j in zip(e[::2], e[1::2]):
        if j - i < 3:
            continue
        a, b = max(i - 20, 0), min(j + 200, len(R))            # 0.1 s before .. 1 s after
        v = (h[j - 1] - h[i]) / ((j - 1 - i) * 0.005)
        hip = R[a:b, [CI("hip_l"), CI("hip_r")]]
        hipt = R[a:b, [CI("hipt_l"), CI("hipt_r")]]
        w_ang = np.gradient(hip, 0.005, axis=0)
        tq = -R[a:b, [CI("tau_hip_l"), CI("tau_hip_r")]]
        k0 = int(np.argmin(load[i:b])) + i
        row = dict(
            v=v,
            t=i * 0.005,
            w_rep=np.abs(R[a:b, [CI("dhip_l"), CI("dhip_r")]]).max(0),
            w_ang=np.abs(w_ang).max(0),
            wt=np.abs(np.gradient(hipt, 0.005, axis=0)).max(),
            tq_max=tq.max(0),
            tq_min=tq.min(0),
            lag=1000 * np.abs(hipt - hip).max(0),
            over=1000 * (hipt[-1] - hip.min(0)),
            load_before=load[a:i].mean(),
            load_min=load[i:b].min(),
            t_min=(k0 - j) * 0.005,
            light=(load[i:b] < 0.05).sum() * 0.005,
            pitch=np.ptp(pitch[a:b]),
            x=np.ptp(x[a:b]),
            wmax=np.abs(R[a:b, [CI("dwhl_l"), CI("dwhl_r")]]).max(),
            hip_min=hip.min(),
            settle=load[b - 40 : b].mean(),
        )
        if "air" in cols:
            air = R[a:b, CI("air")] > 0.5
            row["air_s"] = air.sum() * 0.005
            row["text0"] = " | airborne rule on for %.0f ms, wheel speed at its end %.1f rad/s" % (
                1000 * row["air_s"],
                np.abs(R[a:b, [CI("dwhl_l"), CI("dwhl_r")]][air][-1]).max() if air.any() else 0.0,
            )
        if extra is not None:
            row.update(extra(a, b, i, j))
        out.append(row)
        print(
            "%s thrust at %5.1f s, %.2f m/s (hip target %.1f rad/s, "
            "%.0f ms): hip speed max %.1f / %.1f rad/s by the angle (reported %.1f / %.1f) | torque per hip max %.2f "
            "/ %.2f, min %+.2f / %+.2f N m | "
            "lag max %.0f / %.0f mrad, past the target by %.0f / %.0f | both hips: %.2f before, "
            "min %+.2f at %+.2f s after the end, below 0.05 for %.3f s, %.2f a second later | pitch swing %.1f deg, "
            "place %.0f mm, wheel max %.1f rad/s%s"
            % (
                label,
                row["t"],
                v,
                row["wt"],
                (j - i) * 5,
                row["w_ang"][0],
                row["w_ang"][1],
                row["w_rep"][0],
                row["w_rep"][1],
                row["tq_max"][0],
                row["tq_max"][1],
                row["tq_min"][0],
                row["tq_min"][1],
                row["lag"][0],
                row["lag"][1],
                row["over"][0],
                row["over"][1],
                row["load_before"],
                row["load_min"],
                row["t_min"],
                row["light"],
                row["settle"],
                row["pitch"],
                row["x"],
                row["wmax"],
                row.get("text0", "") + row.get("text", ""),
            )
        )
    return out


def main(argv):
    for path in argv:
        meta = json.load(open(path[:-4] + ".json"))
        cols = meta["columns"] if isinstance(meta["columns"], list) else ast.literal_eval(meta["columns"])
        L = np.fromfile(path, np.float32).reshape(-1, len(cols)).astype(float)
        print("== %s  --hip-thrust %s" % (path.split("run-")[-1][:-4], meta.get("hip_thrust")))
        thrusts(L, cols)


if __name__ == "__main__":
    main(sys.argv[1:])
