"""Imu.sample (plain-float fast path) == R_mount @ g_imu(q) for both quaternion conventions, and the full chain
SimImu (bytes of Damiao's frame format) -> ImuUSB -> Imu gives the body's gravity direction / rates for a random
mounting and attitude."""

import numpy as np


from microchick.simulation import fakehw
from microchick.drivers.imu import Imu, quat_R


def rand_rot(rng):
    q = rng.normal(size=4)
    return quat_R(q / np.linalg.norm(q))


class World:
    def __init__(self, R, w):
        self.R, self.w = R, w

    def body(self):
        return self.R, self.w, np.zeros(3)


rng = np.random.default_rng(1)
worst = 0.0
for k in range(400):
    Rm, conj = rand_rot(rng), bool(k % 2)
    world = World(rand_rot(rng), rng.normal(size=3))
    clock = fakehw.VClock()
    dev = fakehw.SimImu(world, clock, R_mount=Rm, quat_conj=conj, delay=0.0, yaw0=rng.uniform(-3, 3))
    imu = Imu(transport=fakehw.ImuLink(dev), R_mount=Rm, quat_conj=conj, clock=clock)
    imu.configure(outputs="gyro,quat", interval_ms=5)
    clock.t = 0.01
    imu.poll()
    g, w, _ = imu.sample()
    q = imu.dev._data.quat
    g_ref = Rm @ imu.g_imu(q)
    worst = max(worst, np.abs(np.array(g) - g_ref).max(), np.abs(np.array(g) + world.R[2, :]).max(),
                np.abs(np.array(w) - world.w).max())
assert worst < 1e-5, worst
print("IMU OK: 400 random mountings / attitudes / both quaternion conventions, worst error %.1e" % worst)
