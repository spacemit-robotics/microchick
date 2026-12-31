"""Real controller (src/microchick/control/controller.py) against the simulated hardware
(src/microchick/simulation/backend.py), virtual clock.
  drive   : motors off, the robot sinks into a crouch (the hand only keeps it upright) -> START (hold: hips lift it to
            the stand height) -> START (run, hand lets go) -> stand / forward / turn / height / backward / kick / e-stop
  trips   : one injected fault per run (IMU gone, motor silent / fault / hot, pad lost, e-stop, stall, big kick,
            wrong hip / wheel sign in calib) -> expected trip, then all motors off
  delays  : drive with the command / feedback / IMU delays at the top of the training range + jitter
The hardware mounting (motor signs / offsets, IMU rotation and quaternion convention) is deliberately not trivial;
the controller gets it through the same calib dict state/calib.json holds. Exit code 1 on any failure.
  usage: python -m microchick.simulation.checks [all|drive|trips|delays] [--build skeleton|full] [--policy
  models/v5/policy.npz]"""

import argparse
import math
import os
import sys
import time

import numpy as np

from microchick.paths import ROOT


from microchick.calibration import calib as CAL
from microchick.control import config as C
from microchick.control import controller as control
from microchick.drivers import dm_motor as dm
from microchick.policy import spec
from microchick.drivers.imu import Imu
from microchick.simulation.fakehw import FakePad, ImuLink
from microchick.simulation.backend import Sim

PAD = dict(vx_axis=1, vx_sign=-1, wz_axis=3, wz_sign=-1, start=315, estop=304, deadman=310, h_up=307, h_down=308)
TRUTH = {"motors": {"hip_l": {"sign": 1, "offset": 0.37}, "hip_r": {"sign": -1, "offset": -1.2},
                    "wheel_l": {"sign": 1, "offset": 0.0}, "wheel_r": {"sign": -1, "offset": 2.0}},
         "imu": {"R_mount": [[0, -1, 0], [1, 0, 0], [0, 0, 1]], "quat_conj": True}}
FAILS = []


def calib_from(truth):
    c = CAL.load(path="/nonexistent")
    for n, v in truth["motors"].items():
        c["motors"][n].update(v)
    c["imu"].update(truth["imu"])
    c["pad"].update(PAD)
    return c


class Rig:
    def __init__(self, policy, build="skeleton", calib=None, quiet=True, **simkw):
        self.sim = Sim(build=build, truth=TRUTH, **simkw)
        self.clock = self.sim.clock
        motors = [dm.Motor(n, s, m) for n, s, m in C.MOTORS]
        self.bus = dm.MotorBus(self.sim.bus, motors, clock=self.clock)
        c = calib or calib_from(TRUTH)
        self.imu = Imu(transport=ImuLink(self.sim.imu), R_mount=c["imu"]["R_mount"], quat_conj=c["imu"]["quat_conj"],
                       clock=self.clock)
        self.pad = FakePad()
        self.log = control.Logger()
        self.out = []
        say = (lambda s: self.out.append(s)) if quiet else print
        self.ctl = control.Controller(self.bus, self.imu, self.pad, policy, c, self.clock, log=self.log, say=say)
        self.ctl.setup(sleep=lambda dt: self.sim.advance_to(self.clock() + dt))
        self.script, self.t_run, self.max_tilt_run, self.samples = [], None, 0.0, []

    def at(self, t, fn):
        self.script.append((t, fn))

    def on_tick(self, ctl):
        now = self.clock()
        while self.script and self.script[0][0] <= now:
            self.script.pop(0)[1]()
        if ctl.state == control.RUN:
            if self.t_run is None:
                self.t_run = now
            if self.sim.hand and now - self.t_run >= 0.05:
                self.sim.release()
            self.max_tilt_run = max(self.max_tilt_run, self.sim.tilt_deg())
        self.samples.append((now, self.sim.v_fwd(), self.sim.wz(), self.sim.height(), self.sim.tilt_deg()))

    def run(self, t_end):
        self.script.sort(key=lambda x: x[0])
        control.run_loop(self.ctl, self.sim.sleep_until, t_end=t_end, on_tick=self.on_tick)
        return np.array(self.samples)

    def motors_on(self):
        return [m.name for m in self.sim.bus.motors.values() if m.enabled]


def check(ok, what):
    print("  %-4s %s" % ("ok" if ok else "FAIL", what))
    if not ok:
        FAILS.append(what)


def window(S, t0, t1, col):
    k = (S[:, 0] >= t0) & (S[:, 0] < t1)
    return S[k, col]


def start_sequence(r, t_hold=0.3, t_run=1.6):
    r.at(t_hold, lambda: r.pad.press(PAD["start"]))
    r.at(t_run, lambda: r.pad.press(PAD["start"]))


def drive(policy, build, label="drive", **simkw):
    print(
        "== %s (build %s%s)" % (label, build, (", " + ", ".join("%s=%s" % kv for kv in simkw.items())) if simkw else "")
    )
    r = Rig(policy, build=build, **simkw)
    p = r.pad
    start_sequence(r)
    r.at(4.0, lambda: (p.hold(PAD["deadman"]), p.set_axis(PAD["vx_axis"], -1.0)))          # forward 0.3
    r.at(8.0, lambda: (p.set_axis(PAD["vx_axis"], 0.0), p.set_axis(PAD["wz_axis"], -1.0)))  # turn left 1.0
    r.at(11.0, lambda: p.set_axis(PAD["wz_axis"], 0.0))
    for k in range(4):
        r.at(11.2 + 0.2 * k, lambda: p.press(PAD["h_up"]))                                  # 0.1325 -> 0.1525
    for k in range(6):
        r.at(13.2 + 0.2 * k, lambda: p.press(PAD["h_down"]))                                # -> 0.1225
    r.at(15.0, lambda: p.set_axis(PAD["vx_axis"], 1.0))                                     # backward 0.3
    r.at(18.0, lambda: (p.set_axis(PAD["vx_axis"], 0.0), p.hold(PAD["deadman"], False)))
    r.at(19.5, lambda: r.sim.kick([0.5, 0.0]))
    r.at(20.3, lambda: r.sim.kick([0.0, 0.5]))
    r.at(21.0, lambda: p.press(PAD["estop"]))
    t0 = time.time()
    S = r.run(22.0)
    wall = time.time() - t0
    L = r.log.array()
    ctl = r.ctl
    print("   %.1f s simulated in %.1f s wall; events:" % (S[-1, 0], wall))
    for t, e in ctl.events:
        print("     %7.3f %s" % (t, e))
    check(r.t_run is not None and abs(r.t_run - 1.6) < 0.02, "RUN at %.3f s" % (r.t_run or -1))
    check([w for _, w in ctl.trips] == ["e-stop"], "only trip = e-stop: %s" % ctl.trips)
    calm = window(S, 6.0, 8.0, 4).mean()
    check(r.max_tilt_run < 35.0, "max tilt in RUN %.1f deg (trip at %.0f); cruising at 0.3 m/s: %.1f deg" % (
        r.max_tilt_run, C.TILT_TRIP_DEG, calm))
    v = window(S, 6.0, 8.0, 1).mean()
    check(abs(v - 0.3) < 0.08, "forward speed 6-8 s %.3f m/s (cmd 0.3)" % v)
    w = window(S, 9.5, 11.0, 2).mean()
    check(abs(w - 1.0) < 0.3, "yaw rate 9.5-11 s %.2f rad/s (cmd 1.0)" % w)
    h1, h2 = window(S, 12.5, 13.2, 3).mean(), window(S, 14.4, 15.0, 3).mean()
    check(abs(h1 - 0.1525) < 0.008, "height 12.5-13.2 s %.4f m (cmd 0.1525)" % h1)
    check(abs(h2 - 0.1225) < 0.008, "height 14.4-15 s %.4f m (cmd 0.1225)" % h2)
    vb = window(S, 17.0, 18.0, 1).mean()
    check(abs(vb + 0.3) < 0.08, "backward speed 17-18 s %.3f m/s (cmd -0.3)" % vb)
    check(window(S, 19.5, 21.0, 4).max() < 35.0, "kicks 0.5 m/s at 19.5 s (x) and 20.3 s (y): max tilt %.1f deg"
          % window(S, 19.5, 21.0, 4).max())
    roll = np.degrees(np.arcsin(np.clip(L[L[:, 1] == control.CODE[control.RUN], control.COLUMNS.index("g1")], -1, 1)))
    check(np.abs(roll).max() < C.ROLL_TRIP_DEG, "max |roll| in RUN (IMU) %.1f deg (trip %.0f for %.1f s)" % (
        np.abs(roll).max(), C.ROLL_TRIP_DEG, C.ROLL_TRIP_S))
    t_off = next((t for t, e in ctl.events if e.startswith("-> IDLE") and t > 21.0), None)
    check(t_off is not None and t_off - 21.0 < C.DAMP_S + 0.02 and not r.motors_on(),
          "after the e-stop motors off at +%.3f s, enabled: %s" % ((t_off or 99) - 21.0, r.motors_on()))
    runk = L[:, 1] == control.CODE[control.RUN]
    print(
        "   RUN ticks %d, policy %.2f ms mean (this machine), max hip torque %.2f Nm, max wheel torque %.3f Nm, "
        "max |hip - target| %.3f rad"
        % (
            runk.sum(),
            L[runk, 3][L[runk, 3] > 0].mean(),
            np.abs(L[runk][:, [control.COLUMNS.index("tau_hip_l"), control.COLUMNS.index("tau_hip_r")]]).max(),
            np.abs(L[runk][:, [control.COLUMNS.index("tauw_l"), control.COLUMNS.index("tauw_r")]]).max(),
            np.abs(
                L[runk][:, [control.COLUMNS.index("hip_l"), control.COLUMNS.index("hip_r")]]
                - L[runk][:, [control.COLUMNS.index("hipt_l"), control.COLUMNS.index("hipt_r")]]
            ).max(),
        )
    )
    ages = L[runk][:, [control.COLUMNS.index("age_" + n) for n in control.NAMES]]
    print(
        "   longest time without a new frame in RUN: motors %.1f ms, IMU %.1f ms (trip at %.0f / %.0f)"
        % (
            ages.max() * 1e3,
            L[runk, control.COLUMNS.index("imu_age")].max() * 1e3,
            C.FB_STALE_S * 1e3,
            C.IMU_STALE_S * 1e3,
        )
    )
    return r


def trip_case(policy, build, name, inject, expect, t_inject=4.0, calib=None, t_end=7.0, simkw=None, limit_s=0.06):
    r = Rig(policy, build=build, calib=calib, **(simkw or {}))
    start_sequence(r)
    r.at(t_inject, lambda: inject(r))
    r.run(t_end)
    ctl = r.ctl
    first = ctl.trips[0] if ctl.trips else (None, "")
    dt = (first[0] - t_inject) if first[0] is not None else math.inf
    t_off = next((t for t, e in ctl.events if e.startswith("-> IDLE") and first[0] is not None and t > first[0]), None)
    ok = expect in first[1] and dt <= limit_s and t_off is not None and not r.motors_on()
    check(ok, "%-14s -> %-45s after %4.0f ms, motors off %s" % (
        name, repr(first[1])[:45], dt * 1e3, ("+%.0f ms" % ((t_off - first[0]) * 1e3)) if t_off else "NO"))
    return r


def trips(policy, build):
    print("== trips (build %s)" % build)

    def silent(n):
        return lambda r: setattr(r.sim.bus.by_name[n], "silent", True)

    def fault(n, code):
        return lambda r: setattr(r.sim.bus.by_name[n], "fault", code)

    def hot(n):
        return lambda r: r.sim.bus.by_name[n].temps.__setitem__(1, 55)

    def stall(r):
        r.sim.advance_to(r.clock() + 0.03)            # the loop is 30 ms late once

    trip_case(policy, build, "IMU unplugged", lambda r: setattr(r.sim.imu, "dead", True), "IMU data stale")
    trip_case(policy, build, "wheel_l silent", silent("wheel_l"), "no feedback from wheel_l")
    trip_case(policy, build, "hip_r fault", fault("hip_r", 10), "hip_r state over-current")
    trip_case(policy, build, "wheel_r hot", hot("wheel_r"), "wheel_r rotor 55 C")
    trip_case(policy, build, "pad lost", lambda r: setattr(r.pad, "lost", True), "gamepad lost")
    trip_case(policy, build, "e-stop", lambda r: r.pad.press(PAD["estop"]), "e-stop")
    trip_case(policy, build, "loop stall", stall, "late")
    trip_case(policy, build, "kick 4 m/s", lambda r: r.sim.kick([4.0, 0.0]), "tilt", limit_s=1.0)
    def heights(r):
        for k in range(4):
            r.at(r.clock() + 0.2 * k, lambda: r.pad.press(PAD["h_up"]))

    for n in ("hip_l", "wheel_r"):
        bad = calib_from(TRUTH)
        bad["motors"][n]["sign"] *= -1
        if n.startswith("hip"):
            bad["motors"][n]["offset"] = -TRUTH["motors"][n]["offset"]      # still reads 0 at the stand angle
        trip_case(policy, build, "%s sign wrong" % n, heights, "roll" if n.startswith("hip") else "tilt",
                  t_inject=2.5 if n.startswith("hip") else 1.6, calib=bad, limit_s=1.5)
    # hip offset off by 0.5 rad: START has to refuse (no trip, motors never on)
    bad = calib_from(TRUTH)
    bad["motors"]["hip_r"]["offset"] += 0.5
    r = Rig(policy, build=build, calib=bad)
    start_sequence(r)
    r.run(3.0)
    refused = [e for _, e in r.ctl.events if e.startswith("START refused")]
    check(r.ctl.state == control.IDLE and not r.ctl.trips and refused and "hip angles" in refused[0]
          and not any(m.n_cmd for m in r.sim.bus.motors.values()),
          "hip_r offset +0.5 rad -> %s" % (refused[0][:70] if refused else "START not refused"))
    # the motor's own comm timeout: the program dies in RUN (no more commands) -> motors drop out by themselves
    r = Rig(policy, build=build)
    start_sequence(r)
    r.run(4.0)
    t_dead = r.clock()
    r.sim.advance_to(t_dead + 0.2)
    check(not r.motors_on() and all(m.fault == 13 for m in r.sim.bus.motors.values()),
          "program dies in RUN -> motors off by their own timeout (%.0f ms): enabled %s" % (
              r.sim.bus.by_name["hip_l"].regs[dm.RID_TIMEOUT] * 50e-3, r.motors_on()))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("case", nargs="?", default="all", choices=("all", "drive", "trips", "delays"))
    ap.add_argument("--build", default="skeleton", choices=("skeleton", "full"))
    ap.add_argument("--policy", default=os.path.join(ROOT, "models/v5/policy.npz"))
    a = ap.parse_args()
    policy = spec.NpPolicy(a.policy)
    print("policy", a.policy)
    if a.case in ("all", "drive"):
        drive(policy, a.build)
    if a.case in ("all", "delays"):
        drive(policy, a.build, label="delays", d_cmd=0.005, d_fb=0.002, d_imu=0.003, jitter=0.001, seed=3)
    if a.case in ("all", "trips"):
        trips(policy, a.build)
    print("FAILED: %d" % len(FAILS) if FAILS else "ALL CHECKS PASSED")
    for f in FAILS:
        print("  FAIL", f)
    sys.exit(1 if FAILS else 0)


if __name__ == "__main__":
    main()
