"""Drive the robot yourself in the MuJoCo viewer. The real runtime (src/microchick/control/controller.py: same
state machine, trips and
policy as on the K1) talks bytes to the simulated motors / IMU (src/microchick/simulation/backend.py); the keyboard
plays the gamepad.
  macOS : bash scripts/run_sim.sh [--build skeleton|full] [--fast] [--speed 0.5]   (mjpython from the active
  environment)
  Linux : python -m microchick.simulation.viewer ...
Keys (click into the 3D window first):
  Enter        START: 1st = motors on, hips to the stand angle (robot held upright); 2nd = balance (hand lets go)
  Up / Down    forward speed +- 0.1 m/s        Left / Right   turn +- 0.25 rad/s        Space   stop
  = / -        body height up / down 5 mm      P              push (0.4 m/s from a random side)
  E            E-STOP (damp, motors off: it falls)               Backspace   pick it up again (upright, motors off)
  Mouse: drag = orbit, right drag = pan, scroll = zoom; double-click a part, then Ctrl + right drag = pull on it.
  Tab / Shift+Tab: MuJoCo's own side panels.
--fast: the full trained command range (0.8 m/s, 2 rad/s, height 0.112-0.18) instead of the default limits."""
import argparse
import math
import os
import queue
import sys
import time

import mujoco
import mujoco.viewer
import numpy as np

from microchick.paths import ROOT


from microchick.calibration import calib as CAL
from microchick.control import config as C, presets
from microchick.control import controller as control
from microchick.drivers import dm_motor as dm
from microchick.policy import spec
from microchick.simulation.fakehw import FakePad, ImuLink
from microchick.drivers.imu import Imu
from microchick.simulation.backend import Sim

PAD = dict(vx_axis=1, vx_sign=1, wz_axis=3, wz_sign=1, start=1, estop=2, deadman=3, h_up=4, h_down=5)
KEY_ENTER, KEY_BACKSPACE, KEY_RIGHT, KEY_LEFT, KEY_DOWN, KEY_UP = 257, 259, 262, 263, 264, 265
HELP = ("keys (click into the 3D window first): Enter START (twice) | Up/Down speed | Left/Right turn | Space stop | "
        "= / - height | P push | E E-STOP | Backspace pick up | double-click + Ctrl+right drag pull")


class Game:
    def __init__(self, a):
        if a.fast:
            C.VX_LIM, C.WZ_LIM, C.H_LO, C.H_HI = spec.VX_MAX, spec.WZ_MAX, spec.H_MIN, spec.H_MAX
        self.sim = Sim(build=a.build, visual=True, seed=a.seed)
        self.clock = self.sim.clock
        c = CAL.load("/nonexistent")
        c["pad"].update(PAD)
        bus = dm.MotorBus(self.sim.bus, [dm.Motor(n, s, m) for n, s, m in C.MOTORS], clock=self.clock)
        imu = Imu(transport=ImuLink(self.sim.imu), clock=self.clock)
        self.pad = FakePad()
        self.pad.hold(PAD["deadman"])
        policy, digest = presets.load_policy(a.policy)
        self.ctl = control.Controller(bus, imu, self.pad, policy, c, self.clock, say=say)
        defaults = presets.defaults(policy.profile, digest)
        if defaults:
            self.ctl.fric, self.ctl.fric_w, self.ctl.v_amax = defaults
            self.ctl.auto_trim = True
        self.ctl.setup(sleep=lambda dt: self.sim.advance_to(self.clock() + dt))
        self.keys = queue.Queue()
        self.vx = self.wz = 0.0
        self.t_run = None
        self.last_time = self.sim.d.time
        self.rng = np.random.default_rng(a.seed)

    def on_key(self, k):                 # viewer (UI) thread: hand over to the loop
        self.keys.put(k)

    def set_sticks(self):
        self.pad.set_axis(PAD["vx_axis"], self.vx / C.VX_LIM)
        self.pad.set_axis(PAD["wz_axis"], self.wz / C.WZ_LIM)

    def handle_keys(self):
        while not self.keys.empty():
            k = self.keys.get()
            if k == KEY_ENTER:
                self.pad.press(PAD["start"])
            elif k in (KEY_UP, KEY_DOWN):
                self.vx = min(max(self.vx + (0.1 if k == KEY_UP else -0.1), -C.VX_LIM), C.VX_LIM)
            elif k in (KEY_LEFT, KEY_RIGHT):
                self.wz = min(max(self.wz + (0.25 if k == KEY_LEFT else -0.25), -C.WZ_LIM), C.WZ_LIM)
            elif k == ord(" "):
                self.vx = self.wz = 0.0
            elif k == ord("="):
                self.pad.press(PAD["h_up"])
            elif k == ord("-"):
                self.pad.press(PAD["h_down"])
            elif k == ord("E"):
                self.pad.press(PAD["estop"])
            elif k == ord("P"):
                a = self.rng.uniform(0, 2 * math.pi)
                self.sim.kick([0.4 * math.cos(a), 0.4 * math.sin(a)])
                say("push 0.4 m/s towards %.0f deg" % math.degrees(a))
            self.set_sticks()

    def pick_up(self):
        """Backspace: the viewer has reset the data (time 0); put the time back and stand it up, motors off."""
        self.sim.d.time = self.last_time
        if self.ctl.state in (control.HOLD, control.RUN):
            self.ctl.trip("picked up")
        self.sim.reset_pose()
        self.vx = self.wz = 0.0
        self.set_sticks()
        self.t_run = None
        say("picked up: Enter = motors on, Enter = balance")

    def step_to(self, t):
        while self.clock() + 1.0 / C.IO_HZ <= t:
            self.sim.advance_to(self.clock() + 1.0 / C.IO_HZ)
            self.ctl.tick(0.0)
            if self.ctl.state == control.RUN:
                if self.t_run is None:
                    self.t_run = self.clock()
                if self.sim.hand and self.clock() - self.t_run > 0.05:
                    self.sim.release()
            elif self.ctl.state == control.IDLE:
                self.t_run = None
        self.last_time = self.sim.d.time

    def status(self):
        """One terminal line. (Viewer.set_texts would deadlock: it waits for the UI thread while holding the GIL,
        and the UI thread needs the GIL to run the key callback - seen on macOS.)"""
        ctl, s = self.ctl, self.sim
        R = s.d.xmat[s.base].reshape(3, 3)
        roll = math.degrees(math.asin(max(-1.0, min(1.0, -R[2, 1]))))
        nxt = {control.IDLE: "Enter = motors on", control.HOLD: "Enter = balance"}.get(ctl.state, "")
        return ("%-4s cmd v %+.2f turn %+.2f h %.3f | real v %+.2f turn %+.2f h %.3f | tilt %4.1f roll %+5.1f  %s" % (
            ctl.state, ctl.cmd[0], ctl.cmd[1], ctl.cmd[2], s.v_fwd(), s.wz(), s.height(), s.tilt_deg(), roll, nxt))

    def label(self):
        ctl, s = self.ctl, self.sim
        nxt = {control.IDLE: "  [Enter = motors on]", control.HOLD: "  [Enter = balance]"}.get(ctl.state, "")
        return "%s  v %+.2f (cmd %+.2f)  turn %+.2f (cmd %+.2f)%s" % (
            ctl.state,
            s.v_fwd(),
            ctl.cmd[0],
            s.wz(),
            ctl.cmd[1],
            nxt,
        )


def say(line):
    sys.stdout.write("\r\033[K" + line + "\n")
    sys.stdout.flush()


def put_label(v, sim, text):
    """Text above the robot through the user scene (v.lock releases the GIL while waiting, unlike set_texts)."""
    scn = v.user_scn
    scn.ngeom = 0
    mujoco.mjv_initGeom(scn.geoms[0], int(mujoco.mjtGeom.mjGEOM_SPHERE), np.array([0.002, 0, 0]),
                        sim.d.xpos[sim.base] + np.array([0.0, 0.0, 0.16]), np.eye(3).flatten(), np.zeros(4, np.float32))
    scn.geoms[0].label = text[:99]
    scn.ngeom = 1


def pull_force(sim, v):
    """The viewer's mouse perturbation as a force (passive viewers leave applying it to the caller)."""
    p = v.perturb
    if not (p.active & int(mujoco.mjtPertBit.mjPERT_TRANSLATE | mujoco.mjtPertBit.mjPERT_ROTATE)) or p.select <= 0:
        return None
    d = sim.d
    keep = d.xfrc_applied.copy()
    d.xfrc_applied[:] = 0
    mujoco.mjv_applyPerturbForce(sim.m, d, p)
    f = d.xfrc_applied.copy()
    d.xfrc_applied[:] = keep
    return f


def main(argv=None, frames=None, script=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--build", default="full", choices=("skeleton", "full"))
    ap.add_argument("--policy", default=os.path.join(ROOT, "models/v5/policy.npz"))
    ap.add_argument("--fast", action="store_true", help="full trained command range")
    ap.add_argument("--speed", type=float, default=1.0, help="real-time factor (0.5 = slow motion)")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--frames", type=int, help=argparse.SUPPRESS)       # smoke tests: stop after n frames
    a = ap.parse_args(argv)
    frames = a.frames if frames is None else frames
    g = Game(a)
    say("ready (%s build, policy %s)" % (a.build, os.path.relpath(a.policy, ROOT)))
    say(HELP)
    with mujoco.viewer.launch_passive(g.sim.m, g.sim.d, key_callback=g.on_key, show_left_ui=False,
                                      show_right_ui=False) as v:
        v.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        v.cam.trackbodyid = g.sim.base
        v.cam.distance, v.cam.azimuth, v.cam.elevation = 0.8, 135.0, -15.0
        t_wall0, t_sim0, n = time.perf_counter(), g.clock(), 0
        while v.is_running() and (frames is None or n < frames):
            if script:
                script(g, v, n)
            g.handle_keys()
            target = t_sim0 + (time.perf_counter() - t_wall0) * a.speed
            if target - g.clock() > 0.25:                 # fell behind (window dragged, machine busy): skip ahead
                t_wall0, t_sim0 = time.perf_counter(), g.clock()
                target = t_sim0
            g.step_to(target)
            with v.lock():
                g.sim.ext = pull_force(g.sim, v)
                put_label(v, g.sim, g.label())
            v.sync()
            if n % 12 == 0:
                sys.stdout.write("\r\033[K" + g.status())
                sys.stdout.flush()
            if g.sim.d.time < g.last_time - 1e-6:         # Backspace in the viewer reset the data
                g.pick_up()
                v.sync()
            n += 1
            time.sleep(max(0.0, 1.0 / 60 - 0.002))
    return g


def cli():
    main()
    sys.stdout.flush()
    os._exit(0)                  # skip interpreter teardown: GLFW may crash after the window is gone


if __name__ == "__main__":
    cli()
