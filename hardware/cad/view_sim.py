"""MuJoCo viewer: balance -> 0.3 N*s shove -> crouch -> jump -> land, looped in real time."""
import mujoco.viewer
import sim

rob = sim.Robot()
with mujoco.viewer.launch_passive(rob.m, rob.d) as v:
    v.cam.distance, v.cam.azimuth, v.cam.elevation = 0.9, 135, -12
    v.cam.lookat[:] = [0, 0, 0.13]
    while v.is_running():
        sim.run(rob=rob, viewer=v, realtime=True)
