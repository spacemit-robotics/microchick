"""Jumps of a run with `microchick-run --policy ... --jump KP,KP,...`:   python3 tools/analysis/jump_fit.py
logs/run-....f32
Per jump (the height command going to the top at once): the push (how long, hip speed, the torque the drives report -
also against the hip speed while they are asked for more than their limit = the motors' torque at speed), the flight by
the airborne flag, the wheels, the landing, the balance after.
Height = FREE FLIGHT: from the moment the wheels leave (with `--imu-accel`: the accelerometer along the vertical falls
below 0.5 g at the push's end; otherwise: the airborne flag can precede take-off) to the moment the first
hip is pushed in by the ground (0.03 rad over its target, after the legs reached the landing pose) the centre of mass is
a free body. Its rise follows from that time and the legs' length at both ends; the wheels' height from it and the legs'
length in between (legs and wheels = 0.34 of the robot's mass). The time is measured, the heights are computed from it.
Use the flight interval to avoid integrating acceleration spikes at the end of the push."""
import ast
import json
import math
import sys

import numpy as np

TPK = 3.0          # J3507 peak torque by its data sheet, N m
MU = 0.34           # legs and wheels (2 x calf 0.108 + wheel 0.085 kg) of the robot's 1.139 kg (model)
FREE_G = 0.5        # of g along the vertical: below it at the push's end the wheels have left
PUSHED = 0.03       # rad over its target: this hip is pushed in by the ground


def h_table():
    """Hip angle -> height of the body over the wheels' contact (the runtime's table; a straight line without it)."""
    try:

        from microchick.policy.teacher import hip_table
        hs, a = (np.asarray(x, float) for x in hip_table())
        o = np.argsort(a)
        return lambda q: np.interp(q, a[o], hs[o])
    except Exception:
        return lambda q: 0.17 - 0.0795 * (np.asarray(q, float) + 0.451)


def free_flight(R, cols, i, k0, h_of):
    """The free flight of the jump whose push starts at row i (k0 = the airborne flag comes on) -> dict or None:
    ka / kl = rows where the wheels leave / the first hip is pushed in, T, v0 and rise of the centre of mass, clr = the
    wheels' height per row, by = what told the take-off."""
    CI = cols.index
    hip, tgt = R[:, [CI("hip_l"), CI("hip_r")]], R[:, [CI("hipt_l"), CI("hipt_r")]]
    ka, by = k0, "flag"
    if "acc0" in cols and i >= 80 and np.isfinite(R[i - 80:i + 40, CI("acc0")]).all():
        up = -(
            R[i - 80 : i + 40][:, [CI("acc0"), CI("acc1"), CI("acc2")]]
            * R[i - 80 : i + 40][:, [CI("g0"), CI("g1"), CI("g2")]]
        ).sum(1)
        low = np.flatnonzero(up[84:] < FREE_G * up[20:79].mean())
        if len(low):
            ka, by = i + 4 + int(low[0]), "accelerometer"
    ph = R[ka:ka + 200, CI("jump")] if "jump" in cols else np.zeros(0)
    if not (ph == 5).any():
        return None
    k5 = ka + int(np.argmax(ph == 5))
    dip = (hip - tgt).max(1)
    near = np.flatnonzero(dip[k5:k5 + 100] < PUSHED)                    # the legs have reached the landing pose
    if not len(near):
        return None
    kr = k5 + int(near[0])
    hit = np.flatnonzero(dip[kr:kr + 100] > PUSHED)
    if not len(hit) or kr + hit[0] - 1 <= ka:
        return None
    kl = kr + int(hit[0]) - 1
    T = (kl - ka) * 0.005
    L = h_of(hip[ka:kl + 1].mean(1))
    # the centre of mass sits (1 - MU) x leg length over the wheels (+ const)
    v0 = (0.5 * 9.81 * T * T - (1 - MU) * (L[0] - L[-1])) / T
    t = np.arange(kl - ka + 1) * 0.005
    clr = v0 * t - 0.5 * 9.81 * t * t - (1 - MU) * (L - L[0])
    return dict(ka=ka, kl=kl, T=T, v0=v0, rise=v0 * v0 / (2 * 9.81), clr=clr, L=L, by=by)


def jumps(L, cols, extra=None, label="", v_k=0.065):
    CI = cols.index
    R = L[L[:, CI("state")] == 2]
    h = R[:, CI("h")]
    pitch = np.degrees(np.arctan2(R[:, CI("g0")], -R[:, CI("g2")]))
    x = 1000 * 0.0325 * (sum(np.unwrap(R[:, CI("whl_" + s)], period=25.0) for s in "lr") / 2 + np.radians(pitch))
    hip, dhip = R[:, [CI("hip_l"), CI("hip_r")]], R[:, [CI("dhip_l"), CI("dhip_r")]]
    tq = -R[:, [CI("tau_hip_l"), CI("tau_hip_r")]]                    # + = pushing the body up / carrying it
    load = tq.sum(1)
    dw = np.abs(R[:, [CI("dwhl_l"), CI("dwhl_r")]]).max(1)
    tw = np.abs(R[:, [CI("tauw_l"), CI("tauw_r")]]).max(1)
    rate = np.degrees(R[:, CI("w1")])
    air = R[:, CI("air")] > 0.5
    out = []
    h_of = h_table()
    for i in np.flatnonzero(np.diff(h) > 0.02) + 1:
        b = min(i + 700, len(R))
        kp = R[i, CI("kp_hip")] if "kp_hip" in cols else math.nan
        q_t = R[i, CI("hipt_l")]
        on = np.flatnonzero(air[i:min(i + 200, b)])
        row = dict(
            t=i * 0.005,
            kp=kp,
            load_before=load[max(i - 20, 0) : i].mean(),
            pitch_before=pitch[max(i - 20, 0) : i].mean(),
        )
        if len(on):  # the first block of the flag (gaps of <= 2 ticks bridged)
            cut = np.flatnonzero(np.diff(on) > 3)
            k0, k1 = i + on[0], i + (on[cut[0]] if len(cut) else on[-1]) + 1
        else:
            k0 = k1 = i + int(np.argmin(load[i:min(i + 60, b)]))
        ps = slice(i, max(k0, i + 1))
        sat = [
            (abs(dhip[k, s]), tq[k, s])
            for k in range(i + 1, k0)
            for s in (0, 1)
            if kp * (hip[k - 1, s] - q_t) > 1.1 * TPK
        ]
        row.update(
            push=(k0 - i) * 0.005,
            w_max=np.abs(dhip[ps]).max(0),
            tq_max=tq[ps].max(0),
            tq_mean=tq[ps].mean(),
            dw_push=dw[ps].max(),
            rate_push=np.abs(rate[ps]).max(),
            air=(k1 - k0) * 0.005,
            sat=sorted(sat),
        )
        txt = (
            "%s jump at %5.1f s, push kp %g (hips carried %.2f N m, pitch %.1f deg before): push %.0f ms, "
            "hip speed max %.1f / %.1f rad/s, torque per hip max %.2f / %.2f, mean %.2f N m | wheels max %.1f rad/s, "
            "gyro max %.0f deg/s in the push"
            % (
                label,
                row["t"],
                kp,
                row["load_before"],
                row["pitch_before"],
                1000 * row["push"],
                row["w_max"][0],
                row["w_max"][1],
                row["tq_max"][0],
                row["tq_max"][1],
                row["tq_mean"],
                row["dw_push"],
                row["rate_push"],
            )
        )
        if sat:
            txt += "\n     torque at speed while asked for more than %.1f N m (rad/s: N m): %s" % (
                1.1 * TPK,
                "  ".join("%.0f: %.2f" % p for p in sat),
            )
        if k1 - k0 < 2:
            txt += "\n     NO TAKE-OFF by the airborne flag: both hips min %+.2f N m" % load[i:min(i + 60, b)].min()
        else:
            fl = slice(k0, k1)
            half = slice((k0 + k1) // 2, k1)
            land = slice(k1, min(k1 + 60, b))
            after = slice(k1, b)
            q_land = R[k1 - 1, CI("hipt_l")]  # the pose the legs had for the landing
            row.update(
                q_land=q_land,
                hip_min=hip[i:k1].min(0),
                dw_air=dw[fl].max(),
                dw_land=dw[k1 - 1],
                rattle=1000 * np.ptp(hip[half] - R[half][:, [CI("hipt_l"), CI("hipt_r")]], axis=0),
                pitch_land=pitch[k1 - 1],
                tq_land=tq[land].max(0),
                dip=(hip[land] - q_land).max(0),
                t_dip=0.005 * int(np.argmax(hip[land].mean(1))),
                rate_land=np.abs(rate[land]).max(),
                pitch_after=(pitch[after].min(), pitch[after].max()),
                x_after=np.ptp(x[after]),
                tw_after=1000 * tw[after].max(),
                air2=air[k1:b].sum() * 0.005,
                settle=np.degrees(R[b - 200 : b, CI("w1")]).std(),
                n_after=(b - k1) * 0.005,
            )
            txt += (
                "\n"
                "     in the air %.0f ms by the flag | hip angle min %.3f / %.3f (target %.3f, stop -0.676), "
                "hips against their targets in the 2nd half of the flight: range %.0f / %.0f mrad | "
                "wheels max %.1f rad/s in the air, %.1f at landing"
                % (
                    1000 * row["air"],
                    row["hip_min"][0],
                    row["hip_min"][1],
                    q_t,
                    row["rattle"][0],
                    row["rattle"][1],
                    row["dw_air"],
                    row["dw_land"],
                )
            )
            if "jump" in cols:                                   # the leg plan in the air (control.jump_flight)
                ph = R[i:b, CI("jump")]
                k2, k5 = (i + int(np.argmax(ph == p)) if (ph == p).any() else None for p in (2, 5))
                t_exp = 2.0 * v_k * np.abs(dhip[k2]).max() / 9.81 if k2 is not None else math.nan
                kq = k0 + int(np.argmax(hip[fl].mean(1)))
                row.update(
                    t_exp=t_exp,
                    tuck=1000 * 0.0795 * (hip[kq].mean() - hip[k0].mean()),
                    t_tuck=(kq - k0) * 0.005,
                    ready=(k1 - k5) * 0.005 if k5 is not None else math.nan,
                )
                txt += (
                    "\n"
                    "     legs in the air: %.0f mm shorter %.0f ms after take-off (hip %+.3f), "
                    "at the landing pose %+.3f %s | flight expected %.0f ms, was %.0f by the flag (x%.2f)"
                    % (
                        row["tuck"],
                        1000 * row["t_tuck"],
                        hip[kq].mean(),
                        q_land,
                        "%.0f ms before touch-down" % (1000 * row["ready"])
                        if row["ready"] > 0
                        else "NOT before touch-down",
                        1000 * t_exp,
                        1000 * row["air"],
                        row["air"] / t_exp if t_exp > 0 else math.nan,
                    )
                )
            txt += (
                "\n"
                "     landing: pitch %.1f deg, torque per hip max %.2f / %.2f N m, "
                "hips give way %.0f / %.0f mrad (squat about %.0f mm, deepest %.0f ms after touch-down), "
                "gyro max %.0f deg/s | %.1f s after: pitch %.1f..%.1f deg, place %.0f mm, "
                "wheel torque max %.0f mN m, "
                "flag on again %.0f ms, pitch rate %.1f deg/s rms in the last second"
                % (
                    row["pitch_land"],
                    row["tq_land"][0],
                    row["tq_land"][1],
                    1000 * row["dip"][0],
                    1000 * row["dip"][1],
                    1000 * 0.0795 * row["dip"].mean(),
                    1000 * row["t_dip"],
                    row["rate_land"],
                    row["n_after"],
                    row["pitch_after"][0],
                    row["pitch_after"][1],
                    row["x_after"],
                    row["tw_after"],
                    1000 * row["air2"],
                    row["settle"],
                )
            )
        ff = free_flight(R, cols, i, k0, h_of) if k1 - k0 >= 2 else None
        if ff is not None:
            km = int(np.argmax(ff["clr"]))
            row.update(ff_air=ff["T"], ff_clr=1000 * ff["clr"][km], ff_rise=1000 * ff["rise"])
            txt += (
                "\n"
                "     FREE FLIGHT %.0f ms (wheels leave %.0f ms after the push starts by the %s, "
                "first hip pushed in at %.0f ms; flag: on %+.0f, "
                "off %+.0f ms from these) = centre of mass %.2f m/s up, RISES %.0f mm | "
                "WHEELS %.0f mm OFF THE GROUND at most, %.0f ms after leaving (legs %.0f mm shorter there; "
                "%.0f mm shorter at landing than at take-off)"
                % (
                    1000 * ff["T"],
                    5 * (ff["ka"] - i),
                    ff["by"],
                    5 * (ff["kl"] - i),
                    5 * (k0 - ff["ka"]),
                    5 * (k1 - ff["kl"]),
                    ff["v0"],
                    row["ff_rise"],
                    row["ff_clr"],
                    5 * km,
                    1000 * (ff["L"][0] - ff["L"][km]),
                    1000 * (ff["L"][0] - ff["L"][-1]),
                )
            )
        if extra is not None:
            txt += extra(i, k0, k1, row)
        print(txt, flush=True)
        out.append(row)
    return out


def main(argv):
    for path in argv:
        meta = json.load(open(path[:-4] + ".json"))
        cols = meta["columns"] if isinstance(meta["columns"], list) else ast.literal_eval(meta["columns"])
        L = np.fromfile(path, np.float32).reshape(-1, len(cols)).astype(float)
        R = L[L[:, cols.index("state")] == 2]
        print("== %s  --jump %s | RUN %.1f s" % (path.split("run-")[-1][:-4], meta.get("jump"), len(R) * 0.005))
        if not jumps(L, cols, v_k=float(meta.get("config", {}).get("JUMP_V_K", 0.065))):
            print("   no jump in this log")


if __name__ == "__main__":
    main(sys.argv[1:])
