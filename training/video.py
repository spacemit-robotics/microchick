"""Video of a trained policy on the full visual model: stand, drive, turn, crouch / stretch, pushes.
MUJOCO_GL=egl python training/video.py runs/example/policy.npz build/render/rollout.mp4
Physics runs in the training env (meshes stripped); each frame copies qpos into the full model to render."""
import os
import subprocess
import sys

import mujoco
import numpy as np
from PIL import Image, ImageDraw


from microchick.simulation.env import ChickEnv, DT
from microchick.paths import ROOT
from microchick.policy.spec import NpPolicy

# (t_start, vx, wz, h) - held until the next row; pushes as (t, dvx, dvy)
SCHEDULE = [(0.0, 0.0, 0.0, 0.1325), (3.0, 0.4, 0.0, 0.1325), (6.0, 0.4, 1.2, 0.1325), (8.0, 0.0, 0.0, 0.1325),
            (9.0, 0.0, 0.0, 0.115), (11.0, 0.0, 0.0, 0.17), (13.0, -0.4, 0.0, 0.15), (15.5, 0.0, 0.0, 0.1325)]
PUSHES = [(4.5, 0.4, 0.0), (10.0, -0.4, 0.0), (17.0, 0.0, 0.4)]
T_END, FPS, W, H = 19.0, 30, 960, 720


def cmd_at(t):
    c = SCHEDULE[0]
    for row in SCHEDULE:
        if t >= row[0]:
            c = row
    return np.array(c[1:])


def main():
    pol_path, out = sys.argv[1], sys.argv[2]
    pol = NpPolicy(pol_path)
    if abs(pol.hz * DT - 1.0) > 1e-9:
        raise ValueError("Policy frequency differs from CHICK_PROFILE")
    env = ChickEnv(n_envs=1, n_threads=1, seed=11, randomize=False, push=False)
    env.max_t = 1e9
    # deterministic start: the standing entry of the start table, at rest
    k = int(np.argmin([abs(h - env.hip_stand) for h, _ in env.table]))
    env.place([0], env.table[k][1], env.table[k][0])
    m = mujoco.MjModel.from_xml_path(os.path.join(ROOT, "resources/mjcf/chick.xml"))
    d = mujoco.MjData(m)
    r = mujoco.Renderer(m, H, W)
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.distance, cam.azimuth, cam.elevation = 0.9, 135.0, -12.0
    ff = subprocess.Popen(
        [
            "ffmpeg",
            "-y",
            "-loglevel",
            "error",
            "-f",
            "rawvideo",
            "-pix_fmt",
            "rgb24",
            "-s",
            "%dx%d" % (W, H),
            "-r",
            str(FPS),
            "-i",
            "-",
            "-c:v",
            "libx264",
            "-pix_fmt",
            "yuv420p",
            "-crf",
            "20",
            out,
        ],
        stdin=subprocess.PIPE,
    )
    log, nxt, pushes, falls = [], 0.0, list(PUSHES), 0
    look = np.zeros(3)
    for step in range(round(T_END / DT)):
        t = step * DT
        cmd = cmd_at(t)
        env.cmd[0], env.t_cmd[0] = cmd, 1e9
        env.cmd_t[:] = env.cmd
        if pushes and t >= pushes[0][0]:
            _, dvx, dvy = pushes.pop(0)
            env.state[0, env.i_qvel:env.i_qvel + 2] += [dvx, dvy]
        o, rew, done, info, _ = env.step(pol(env.obs()))
        t = (step + 1) * DT
        s = env.measure(env.state)
        if info["fell"][0]:
            falls += 1
        log.append(
            (t, *cmd, s["v_fwd"][0], s["wz"][0], s["z"][0], np.degrees(np.arcsin(np.clip(s["g_b"][0, 0], -1, 1))))
        )
        if t >= nxt:
            d.qpos[:] = s["qpos"][0]
            mujoco.mj_forward(m, d)
            look = (
                d.xpos[m.body("base_link").id].copy() if t < 0.02 else 0.9 * look + 0.1 * d.xpos[m.body("base_link").id]
            )
            cam.lookat[:] = [look[0], look[1], 0.12]
            r.update_scene(d, camera=cam)
            img = Image.fromarray(r.render())
            g = ImageDraw.Draw(img)
            g.rectangle([8, 8, 470, 92], fill=(255, 255, 255))
            g.text((16, 14), "t %5.2f s   %s" % (t, "FELL" if falls else ""), fill=(0, 0, 0))
            g.text(
                (16, 34),
                "cmd  vx %+.2f m/s   wz %+.2f rad/s   h %.0f mm" % (cmd[0], cmd[1], cmd[2] * 1000),
                fill=(0, 0, 0),
            )
            g.text(
                (16, 54),
                "real vx %+.2f m/s   wz %+.2f rad/s   h %.0f mm" % (s["v_fwd"][0], s["wz"][0], s["z"][0] * 1000),
                fill=(0, 0, 0),
            )
            if any(abs(t - p[0]) < 0.4 for p in PUSHES):
                g.text((16, 74), "PUSH", fill=(200, 0, 0))
            ff.stdin.write(np.asarray(img).tobytes())
            nxt += 1.0 / FPS
    ff.stdin.close()
    r.close()
    env.close()
    if ff.wait():
        raise RuntimeError("ffmpeg failed")
    L = np.array(log)
    np.savetxt(
        out.replace(".mp4", ".csv"), L, delimiter=",", fmt="%.4f", header="t,cmd_vx,cmd_wz,cmd_h,vx,wz,z,pitch_deg"
    )
    for a, b in zip([row[0] for row in SCHEDULE], [row[0] for row in SCHEDULE[1:]] + [T_END]):
        w = (L[:, 0] > a + min(1.0, (b - a) / 2)) & (L[:, 0] <= b)
        print("%5.1f-%5.1f s  cmd %+.2f %+.2f %.4f  ->  vx %+.3f  wz %+.3f  z %.4f  pitch %+.1f" % (
            a, b, *cmd_at(a), L[w, 4].mean(), L[w, 5].mean(), L[w, 6].mean(), L[w, 7].mean()))
    print("falls", falls, "->", out)


if __name__ == "__main__":
    main()
