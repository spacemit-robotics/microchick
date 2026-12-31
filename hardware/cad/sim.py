"""MuJoCo physics checks for the microchick robot.

Controller (what the K1 would run, here with ground-truth state; motors in MIT mode over CAN):
- wheels: LQR on the wheel-inverted-pendulum reduced from the model's own mass
  properties at the current leg height, plus a yaw-rate damper;
- hips: PD+I to the hip angle for a target axle height (4-bar via params);
- every motor torque passes a torque-speed limit (linear from peak torque at
  stall to zero at the no-load speed at the 21 V bus).
"""
import json
import math
from pathlib import Path
import sys

import mujoco
import numpy as np
from scipy.linalg import solve_continuous_are

from microchick import geometry as P

XML = "resources/mjcf/chick.xml"
mass_props = Path("build/mass_props.json") if __name__ == "__main__" else Path("resources/mass_props.json")
mp = json.loads(mass_props.read_text())
TPK_H, TPK_W = P.J3507["tpk"], P.H3510["tpk"]
W_HIP, W_WHL = mp["w_hip"], mp["w_wheel"]
R = P.R_WHEEL / 1000.0
G = 9.81
SIDES = ("l", "r")


def torque_cap(tau, w, tpk, w0):
    cap = tpk * max(0.0, 1.0 - abs(w) / w0) if tau * w > 0 else tpk
    return float(np.clip(tau, -cap, cap))


class Robot:
    def __init__(self, xml=XML):
        self.m = mujoco.MjModel.from_xml_path(xml)
        self.d = mujoco.MjData(self.m)
        m = self.m
        self.base = m.body("base_link").id
        self.wheels = [m.body("wheel_" + s).id for s in SIDES]
        self.nonwheel = [i for i in range(1, m.nbody) if i not in self.wheels]
        self.M = m.body_mass[self.nonwheel].sum()
        self.jq = {}
        self.jv = {}
        for s in SIDES:
            for j in ("hip", "knee", "shoulder", "wheel"):
                jid = m.joint(f"{j}_{s}").id
                self.jq[f"{j}_{s}"] = m.jnt_qposadr[jid]
                self.jv[f"{j}_{s}"] = m.jnt_dofadr[jid]
        self.act = {m.actuator(n).name: m.actuator(n).id for n in ("hip_l", "hip_r", "wheel_l", "wheel_r")}
        self.floor = m.geom("floor").id
        self.cwheel = [m.geom("c_wheel_" + s).id for s in SIDES]
        self.cbody = m.geom("c_body").id
        self.jacp = np.zeros((3, m.nv))
        self.jacr = np.zeros((3, m.nv))

    # -------------------------------------------------------------- pose helpers
    def set_leg(self, z):
        q = P.joint_angles(P.leg_pose(z))
        for s in SIDES:
            self.d.qpos[self.jq["hip_" + s]] = q["hip"]
            self.d.qpos[self.jq["knee_" + s]] = q["knee"]
            self.d.qpos[self.jq["shoulder_" + s]] = q["shoulder"]
        return q

    def place_balanced(self, z):
        m, d = self.m, self.d
        mujoco.mj_resetData(m, d)
        self.set_leg(z)
        d.qpos[0:3] = [0, 0, R - z / 1000.0]
        d.qpos[3:7] = [1, 0, 0, 0]
        mujoco.mj_kinematics(m, d)
        com, axle = self.com_axle()
        r = com - axle
        th = math.atan2(-r[0], r[2])           # rotate about the axle until the COM is above it
        c, s_ = math.cos(th), math.sin(th)
        Ry = np.array([[c, 0, s_], [0, 1, 0], [-s_, 0, c]])
        d.qpos[0:3] = axle + Ry @ (d.qpos[0:3] - axle)
        d.qpos[3:7] = [math.cos(th / 2), 0, math.sin(th / 2), 0]
        d.qpos[2] += 0.0002                     # start 0.2 mm above the floor
        mujoco.mj_forward(m, d)
        return th

    def com_axle(self):
        d, m = self.d, self.m
        com = (m.body_mass[self.nonwheel, None] * d.xipos[self.nonwheel]).sum(0) / self.M
        axle = d.xpos[self.wheels].mean(0)
        return com, axle

    # -------------------------------------------------------------- reduced pendulum model
    def pendulum(self):
        m, d = self.m, self.d
        com, axle = self.com_axle()
        r = com - axle
        com_height = math.hypot(r[0], r[2])
        Ib = 0.0
        for i in self.nonwheel:
            Rm = d.ximat[i].reshape(3, 3)
            Iw = Rm @ np.diag(m.body_inertia[i]) @ Rm.T
            dd = d.xipos[i] - com
            Ib += Iw[1, 1] + m.body_mass[i] * (dd[0] ** 2 + dd[2] ** 2)
        mw = m.body_mass[self.wheels].sum()
        Iwh = 0.0
        for i in self.wheels:
            Rm = d.ximat[i].reshape(3, 3)
            Iwh += (Rm @ np.diag(m.body_inertia[i]) @ Rm.T)[1, 1]
        return dict(M=self.M, l=com_height, Ib=Ib, mw=mw, Iw=Iwh)

    def lqr(self, Q=(20.0, 8.0, 300.0, 6.0), Rw=40.0):
        p = self.pendulum()
        a11 = p["M"] + p["mw"] + p["Iw"] / R ** 2
        a12 = p["M"] * p["l"]
        a22 = p["Ib"] + p["M"] * p["l"] ** 2
        Ai = np.linalg.inv([[a11, a12], [a12, a22]])
        c = Ai @ np.array([0.0, p["M"] * G * p["l"]])
        b = Ai @ np.array([1.0 / R, -1.0])
        A = np.array([[0, 1, 0, 0], [0, 0, c[0], 0], [0, 0, 0, 1], [0, 0, c[1], 0]])
        B = np.array([[0], [b[0]], [0], [b[1]]])
        S = solve_continuous_are(A, B, np.diag(Q), np.array([[Rw]]))
        K = (B.T @ S / Rw).ravel()
        poles = np.linalg.eigvals(A - B @ K[None, :])
        return K, p, poles

    # -------------------------------------------------------------- measured state
    def state(self):
        m, d = self.m, self.d
        Rb = d.xmat[self.base].reshape(3, 3)
        fx = Rb[:, 0].copy()
        fx[2] = 0.0
        fx /= np.linalg.norm(fx)
        com, axle = self.com_axle()
        vcom = np.zeros(3)
        for i in self.nonwheel:
            mujoco.mj_jacBodyCom(m, d, self.jacp, None, i)
            vcom += m.body_mass[i] * (self.jacp @ d.qvel)
        vcom /= self.M
        vax = np.zeros(3)
        for i in self.wheels:
            mujoco.mj_jacBody(m, d, self.jacp, None, i)
            vax += self.jacp @ d.qvel
        vax /= 2
        r = com - axle
        dx, dz = r @ fx, r[2]
        vr = vcom - vax
        phi = math.atan2(dx, dz)
        dphi = ((vr @ fx) * dz - vr[2] * dx) / (dx * dx + dz * dz)
        wz = (Rb @ d.qvel[3:6])[2]
        pitch = math.atan2(Rb[0, 2], Rb[2, 2])
        return dict(phi=phi, dphi=dphi, v=vax @ fx, x=axle @ fx, yaw_rate=wz, pitch=pitch,
                    com=com, axle=axle)

    def contacts(self):
        d = self.d
        wheel = [False, False]
        body = False
        for i in range(d.ncon):
            c = d.contact[i]
            g = {c.geom1, c.geom2}
            if self.floor in g:
                for k in range(2):
                    if self.cwheel[k] in g:
                        wheel[k] = True
                if self.cbody in g:
                    body = True
        return wheel, body


YAW_D = 0.02    # Nm per rad/s; + on the left wheel, - on the right. Both wheel joints turn about +y, so a
                # positive torque drives a wheel forward and left-forward / right-back turns the robot to the
                # right (negative yaw rate): the damper must put the yaw rate's own sign on the left wheel.


class Controller:
    def __init__(self, rob):
        self.rob = rob
        self.z_target = P.Z_STAND
        self.kp, self.kd, self.ki = 40.0, 0.8, 150.0
        self.integ = {s: 0.0 for s in SIDES}
        self.x_ref = None
        self.v_ref = 0.0
        self.K = None
        self.K_z = None
        self.mode = "balance"       # balance | push | retract | flight | land
        self.hip_override = None
        self.pitch_hold = None      # (pitch_ref) during the push: wheels hold body pitch
        self.kph, self.kdh = 6.0, 0.6

    def gains_for(self, z):
        if self.K_z is None or abs(self.K_z - z) > 4.0:
            d = self.rob.d
            save = d.qpos.copy(), d.qvel.copy()
            q = d.qpos.copy()
            # evaluate the pendulum at the target leg height in a scratch copy
            rob2 = self.rob
            qs = P.joint_angles(P.leg_pose(z))
            for s in SIDES:
                d.qpos[rob2.jq["hip_" + s]] = qs["hip"]
                d.qpos[rob2.jq["knee_" + s]] = qs["knee"]
                d.qpos[rob2.jq["shoulder_" + s]] = qs["shoulder"]
            mujoco.mj_kinematics(rob2.m, d)
            self.K, self.p, self.poles = rob2.lqr()
            d.qpos[:] = q
            d.qvel[:] = save[1]
            mujoco.mj_kinematics(rob2.m, d)
            self.K_z = z
        return self.K

    def step(self, dt, t):
        rob, d = self.rob, self.rob.d
        st = rob.state()
        wheel_c, _ = rob.contacts()
        on_ground = any(wheel_c)
        if self.x_ref is None:
            self.x_ref = st["x"]
        self.x_ref += self.v_ref * dt
        out = {}
        # ---------------- hips
        qd = P.joint_angles(P.leg_pose(self.z_target))["hip"]
        for s in SIDES:
            q = d.qpos[rob.jq["hip_" + s]]
            w = d.qvel[rob.jv["hip_" + s]]
            if self.hip_override is not None:
                tau = self.hip_override
            else:
                e = qd - q
                self.integ[s] = float(np.clip(self.integ[s] + e * dt, -0.01, 0.01))
                tau = self.kp * e - self.kd * w + (self.ki * self.integ[s] if self.mode == "balance" else 0.0)
            out["hip_" + s] = torque_cap(tau, w, TPK_H, W_HIP)
        # ---------------- wheels
        Rb = d.xmat[rob.base].reshape(3, 3)
        wy = (Rb @ d.qvel[3:6])[1]
        if on_ground and self.mode in ("push", "retract") and self.pitch_hold is not None:
            # wheel reaction holds the body pitch while the leg force acts off the COM
            tau = self.kph * (st["pitch"] - self.pitch_hold) + self.kdh * wy
            yaw = YAW_D * st["yaw_rate"]
        elif on_ground and self.mode != "flight":
            K = self.gains_for(self.z_target if self.mode in ("balance", "land") else P.Z_STAND)
            s_vec = np.array([st["x"] - self.x_ref, st["v"] - self.v_ref, st["phi"], st["dphi"]])
            tau = float(-K @ s_vec)
            yaw = YAW_D * st["yaw_rate"]
        else:
            tau, yaw = 0.0, 0.0
        for k, s in enumerate(SIDES):
            w = d.qvel[rob.jv["wheel_" + s]]
            out["wheel_" + s] = torque_cap(0.5 * tau + (yaw if k == 0 else -yaw), w, TPK_W, W_WHL)
        for n, v in out.items():
            d.ctrl[rob.act[n]] = v
        return st, out, wheel_c


def run(scenario="all", log_every=10, viewer=None, realtime=False, push_cut=-135.0, hold=True,
        push_torque=None, cb=None, rob=None):
    rob = rob or Robot()
    m, d = rob.m, rob.d
    th0 = rob.place_balanced(P.Z_STAND)
    ctl = Controller(rob)
    ctl.gains_for(P.Z_STAND)
    dt = m.opt.timestep
    ctrl_every = 2                      # 1 kHz control at 0.5 ms physics
    log = []
    ev = {"lean_deg": math.degrees(th0), "K": list(ctl.K), "poles": [complex(p) for p in ctl.poles],
          "pend": ctl.p}
    T = dict(push=1.5, crouch=3.0, jump=4.2, end=7.5)
    jump = dict(t0=None, t_lift=None, t_land=None, max_clear=0.0, com0=None, com_max=-1, push_end=None)
    loads = dict(ground_N=0.0, loop_N=0.0, knee_N=0.0, hip_N=0.0, shoulder_N=0.0, max_hipz=-1e9, t_ground=0.0)
    f6 = np.zeros(6)
    t = 0.0
    step = 0
    st, out, wc = ctl.step(dt, 0.0)
    import time as _time
    wall0 = _time.time()
    while t < T["end"]:
        # ------------- schedule
        if T["push"] <= t < T["push"] + 0.1:
            d.xfrc_applied[rob.base, 0] = 3.0             # 0.3 N*s forward shove
        else:
            d.xfrc_applied[rob.base, 0] = 0.0
        if T["crouch"] <= t < T["jump"] - 0.4:
            a = min(1.0, (t - T["crouch"]) / 0.6)
            ctl.z_target = P.Z_STAND + (P.Z_CROUCH - 2.0 - P.Z_STAND) * a
        if t >= T["jump"] and ctl.mode == "balance" and jump["t0"] is None:
            ctl.mode = "push"
            ctl.hip_override = -(push_torque or TPK_H)    # extend (hip angle decreasing)
            ctl.pitch_hold = st["pitch"] if hold else None
            jump["t0"] = t
            jump["com0"] = st["com"][2]
        if ctl.mode == "push":
            hz = (d.xpos[rob.wheels[0]][2] - d.xpos[rob.base][2]) * 1000
            # stop the push before the end stop (axle 150 mm below the hip, limit 158)
            if hz <= push_cut:
                ctl.mode = "retract"
                ctl.hip_override = None
                ctl.z_target = -100.0            # touch down with the leg at stand length
                ctl.kp, ctl.kd = 60.0, 1.0
                jump["push_end"] = t
        if ctl.mode == "retract" and not any(wc):
            ctl.mode = "flight"
            jump["t_lift"] = t
        if ctl.mode == "flight":
            if any(wc):
                ctl.mode = "land"
                jump["t_land"] = t
                ctl.z_target = P.Z_STAND
                ctl.kp, ctl.kd = 35.0, 1.2
            else:
                clear = min(d.xpos[w][2] for w in rob.wheels) - R
                jump["max_clear"] = max(jump["max_clear"], clear)
        if ctl.mode == "land" and t - jump["t_land"] > 0.4:
            ctl.mode = "balance"
            ctl.kp, ctl.kd = 40.0, 0.8
            ctl.x_ref = st["x"]
        if jump["t0"] is not None:
            jump["com_max"] = max(jump["com_max"], st["com"][2])
        # ------------- control + physics
        if step % ctrl_every == 0:
            st, out, wc = ctl.step(dt * ctrl_every, t)
        mujoco.mj_step(m, d)
        t += dt
        if cb is not None:
            cb(t, rob)
        step += 1
        if step % 4 == 0:
            mujoco.mj_rnePostConstraint(m, d)
            fn = 0.0
            for i in range(d.ncon):
                cc = d.contact[i]
                if rob.floor in (cc.geom1, cc.geom2):
                    mujoco.mj_contactForce(m, d, i, f6)
                    fn += f6[0]
            if fn > loads["ground_N"]:
                loads["ground_N"], loads["t_ground"] = fn, t
            for s_ in SIDES:
                for key, body in (("knee_N", "calf_"), ("hip_N", "thigh_"), ("shoulder_N", "link_")):
                    loads[key] = max(loads[key], float(np.linalg.norm(d.cfrc_int[m.body(body + s_).id][3:6])))
            rows = [i for i in range(d.nefc) if d.efc_type[i] == mujoco.mjtConstraint.mjCNSTR_EQUALITY]
            if rows:
                ff = d.efc_force[rows].reshape(-1, 3)
                loads["loop_N"] = max(loads["loop_N"], float(np.linalg.norm(ff, axis=1).max()))
            if jump["t_land"] is not None:
                loads["max_hipz"] = max(loads["max_hipz"], (d.xpos[rob.wheels[0]][2] - d.xpos[rob.base][2]) * 1000)
        if step % log_every == 0:
            _, body_hit = rob.contacts()
            hz = (d.xpos[rob.wheels[0]][2] - d.xpos[rob.base][2]) * 1000
            log.append([t, st["phi"], st["dphi"], st["pitch"], st["v"], st["x"], hz, st["com"][2],
                        out["hip_l"], out["hip_r"], out["wheel_l"], out["wheel_r"],
                        d.qvel[rob.jv["hip_l"]], d.qvel[rob.jv["wheel_l"]], float(wc[0]), float(wc[1]),
                        float(body_hit), min(d.xpos[w][2] for w in rob.wheels) - R,
                        d.efc_pos[:0].sum() if False else 0.0])
        if viewer is not None and step % 33 == 0:
            viewer.sync()
            if realtime:
                lag = t - (_time.time() - wall0)
                if lag > 0:
                    _time.sleep(lag)
            if not viewer.is_running():
                break
    L = np.array(log)
    cols = ["t", "phi", "dphi", "pitch", "v", "x", "hipz", "comz", "tau_hip_l", "tau_hip_r", "tau_whl_l",
            "tau_whl_r", "w_hip_l", "w_whl_l", "c_l", "c_r", "body_contact", "wheel_clear", "_"]
    ev["loads"] = loads
    return rob, ctl, L, cols, ev, jump, T


def summarise(L, cols, ev, jump, T):
    c = {n: i for i, n in enumerate(cols)}
    t = L[:, c["t"]]
    out = dict(ev)

    def win(a, b):
        return (t >= a) & (t < b)
    s = win(0.5, T["push"])
    out["stand_phi_deg_rms"] = float(np.degrees(np.sqrt(np.mean(L[s, c["phi"]] ** 2))))
    out["stand_body_pitch_deg"] = float(np.degrees(L[s, c["pitch"]].mean()))
    out["stand_hip_torque_Nm"] = float(np.abs(L[s, c["tau_hip_l"]]).mean())
    out["stand_wheel_torque_Nm"] = float(np.abs(L[s, c["tau_whl_l"]]).mean())
    p = win(T["push"], T["crouch"])
    out["push_max_phi_deg"] = float(np.degrees(np.abs(L[p, c["phi"]]).max()))
    out["push_max_travel_m"] = float(np.abs(L[p, c["x"]] - L[s, c["x"]].mean()).max())
    out["push_wheel_torque_peak"] = float(np.abs(L[p, c["tau_whl_l"]]).max())
    out["push_recovered_phi_deg"] = float(np.degrees(np.abs(L[win(T["crouch"] - 0.3, T["crouch"]), c["phi"]]).max()))
    cr = win(T["jump"] - 0.3, T["jump"])
    out["crouch_hip_torque_Nm"] = float(np.abs(L[cr, c["tau_hip_l"]]).mean())
    out["crouch_axle_z_mm"] = float(L[cr, c["hipz"]].mean())
    j = win(T["jump"], T["end"])
    out["jump"] = {k: (float(v) if v is not None else None) for k, v in jump.items()}
    out["jump_wheel_clearance_mm"] = jump["max_clear"] * 1000
    out["jump_com_rise_mm"] = (jump["com_max"] - jump["com0"]) * 1000 if jump["com0"] else None
    out["jump_push_time_ms"] = (jump["push_end"] - jump["t0"]) * 1000 if jump["push_end"] else None
    out["jump_hip_speed_peak_rad_s"] = float(np.abs(L[j, c["w_hip_l"]]).max())
    out["landing_max_phi_deg"] = float(np.degrees(np.abs(L[j, c["phi"]]).max()))
    out["end_phi_deg"] = float(np.degrees(np.abs(L[t > T["end"] - 0.5, c["phi"]]).max()))
    out["body_touched_ground"] = bool(L[:, c["body_contact"]].max() > 0)
    out["min_axle_z_mm"] = float(L[:, c["hipz"]].min())
    out["hip_torque_peak_Nm"] = float(np.abs(L[:, [c["tau_hip_l"], c["tau_hip_r"]]]).max())
    out["wheel_torque_peak_Nm"] = float(np.abs(L[:, [c["tau_whl_l"], c["tau_whl_r"]]]).max())
    return out


GATE = dict(landing_max_phi_deg=12.0, end_phi_deg=2.0, push_recovered_phi_deg=2.0)
SWEEP = [
    ("push cut -133 mm", dict(push_cut=-133.0)),
    ("push cut -137 mm", dict(push_cut=-137.0)),
    ("push torque -5%", dict(push_torque=0.95 * TPK_H)),
    ("mass -3%", dict(mass=0.97)),
    ("mass +3%", dict(mass=1.03)),
    ("mass -6%", dict(mass=0.94)),
    ("mass +6%", dict(mass=1.06)),
]


def variant(args):
    label, kw = args
    kw = dict(kw)
    rob = Robot()
    k = kw.pop("mass", 1.0)
    rob.m.body_mass[rob.nonwheel] *= k
    rob.m.body_inertia[rob.nonwheel] *= k
    rob.M = rob.m.body_mass[rob.nonwheel].sum()
    rob, ctl, L, cols, ev, jump, T = run(rob=rob, **kw)
    return label, summarise(L, cols, ev, jump, T)


def gate(label, r):
    bad = ["%s %.1f > %.1f" % (k, r[k], v) for k, v in GATE.items() if not r[k] < v]
    if r["body_touched_ground"]:
        bad.append("body touched the ground")
    print(
        "%-4s %-18s landing %5.1f deg  end %5.2f deg  leg bottom %6.1f mm  knee %4.0f N  wheel peak %.2f Nm  clear "
        "%3.0f mm  %s"
        % (
            "BAD" if bad else "OK",
            label,
            r["landing_max_phi_deg"],
            r["end_phi_deg"],
            r["loads"]["max_hipz"],
            r["loads"]["knee_N"],
            r["wheel_torque_peak_Nm"],
            r["jump_wheel_clearance_mm"],
            "; ".join(bad),
        ),
        flush=True,
    )
    return dict(
        label=label,
        ok=not bad,
        why=bad,
        landing_max_phi_deg=r["landing_max_phi_deg"],
        end_phi_deg=r["end_phi_deg"],
        max_hipz=r["loads"]["max_hipz"],
        knee_N=r["loads"]["knee_N"],
    )


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--cut", type=float, default=-135.0)
    ap.add_argument("--nohold", action="store_true")
    ap.add_argument("--torque", type=float, default=None)
    a = ap.parse_args()
    rob, ctl, L, cols, ev, jump, T = run(push_cut=a.cut, hold=not a.nohold, push_torque=a.torque)
    res = summarise(L, cols, ev, jump, T)
    np.savez("build/sim_log.npz", L=L, cols=np.array(cols))
    res["poles"] = [str(np.round(p, 2)) for p in res["poles"]]
    for k, v in res.items():
        print(f"{k:28s} {v}")
    import multiprocessing as mpc
    rows = [gate("nominal", res)]
    with mpc.Pool(len(SWEEP)) as pool:
        for label, r in pool.map(variant, SWEEP):
            rows.append(gate(label, r))
    res["gate"] = rows
    json.dump(res, open("build/sim_result.json", "w"), indent=1, default=float)
    nbad = sum(not r["ok"] for r in rows)
    print("SIM GATE: %d runs, %d failed" % (len(rows), nbad), flush=True)
    sys.exit(1 if nbad else 0)
