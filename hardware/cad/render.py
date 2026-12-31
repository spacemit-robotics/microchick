"""Stills + video of the chick (offscreen MuJoCo)."""
import math
import os
import subprocess
import mujoco
import params as P
import sim

OUT = "build/render"
os.makedirs(OUT, exist_ok=True)
W, H = 1280, 960


def cam(lookat, dist, az, el):
    c = mujoco.MjvCamera()
    c.type = mujoco.mjtCamera.mjCAMERA_FREE
    c.lookat[:] = lookat
    c.distance, c.azimuth, c.elevation = dist, az, el
    return c


def still(rob, r, name, z, az, el, dist=0.62, opt=None):
    th = rob.place_balanced(z)
    com, axle = rob.com_axle()
    r.update_scene(rob.d, camera=cam([axle[0], 0, 0.11], dist, az, el), scene_option=opt)
    from PIL import Image
    Image.fromarray(r.render()).save(f"{OUT}/{name}.png")
    print("still", name, "lean %.1f deg" % math.degrees(th))


rob = sim.Robot()
r = mujoco.Renderer(rob.m, H, W)
still(rob, r, "stand_34", P.Z_STAND, 140, -12)
still(rob, r, "stand_front", P.Z_STAND, 180, -4)
still(rob, r, "stand_side", P.Z_STAND, 90, -4)
still(rob, r, "stand_back34", P.Z_STAND, 40, -15)
still(rob, r, "crouch_side", P.Z_CROUCH, 90, -4)
still(rob, r, "extended_side", P.Z_EXT, 90, -4, dist=0.7)
# x-ray: hide the shell + wings so the 4-bar shows
opt = mujoco.MjvOption()
m = rob.m
for g in range(m.ngeom):
    n = m.geom(g).name
    if any(k in n for k in ("shell", "wing", "tuft", "tail")):
        m.geom_rgba[g, 3] = 0.12
still(rob, r, "xray_side", P.Z_STAND, 90, -4)
still(rob, r, "xray_34", P.Z_STAND, 130, -18)
for g in range(m.ngeom):
    if m.geom_rgba[g, 3] < 0.2:
        m.geom_rgba[g, 3] = 1.0

# video of the physics run, 30 fps at 0.5x speed for the jump part
fps, frames = 30, []
nxt = [0.0]
r2 = mujoco.Renderer(rob.m, 720, 960)
def cb(t, rb):
    slow = 0.25 if 4.15 <= t <= 4.9 else 1.0
    if t >= nxt[0]:
        com, axle = rb.com_axle()
        r2.update_scene(rb.d, camera=cam([axle[0], axle[1], 0.13], 0.85, 135, -10))
        frames.append(r2.render().copy())
        nxt[0] = t + slow / fps
rob2, ctl, L, cols, ev, jump, T = sim.run(cb=cb)
r2 = mujoco.Renderer(rob2.m, 720, 960)  # (renderer bound to first model; rob2 shares the same xml)
print("frames", len(frames))
p = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "960x720",
                      "-r", str(fps), "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20",
                      f"{OUT}/sim_balance_push_jump.mp4"], stdin=subprocess.PIPE)
for f in frames:
    p.stdin.write(f.tobytes())
p.stdin.close()
p.wait()
print("video done")
