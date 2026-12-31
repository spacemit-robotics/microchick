"""DM-IMU-L1 over USB through Damiao's own driver (dm-imu 1.0.0): body rates and gravity direction in the
robot frame (x forward, y left, z up - the frame the policy was trained in).
  mounting: v_robot = R_mount @ v_imu (state/calib.json, from microchick-check imu)
  g_b = gravity direction in the body frame = -(third row of the body->world rotation), as in
  microchick.simulation.env.ChickEnv.measure;
  quat_conj says whether the module's quaternion is world->body (fixed at calibration against the accelerometer)."""
import time

import numpy as np

from dm_imu import ImuUSB


def quat_R(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


class Imu:
    def __init__(self, port=None, transport=None, R_mount=None, quat_conj=False, clock=time.monotonic):
        if transport is None and port is not None:
            from microchick.drivers.ports import (
                RawSerial,
            )  # vendor SerialTransport re-sets the pyserial timeout (tcsetattr) every read

            transport = RawSerial(port)
        self.dev = ImuUSB(port, transport=transport, timeout=0.3)
        self.dev.open()
        self.R = np.eye(3) if R_mount is None else np.asarray(R_mount, float)
        self.Rl = self.R.tolist()
        self.conj, self.clock = bool(quat_conj), clock
        self.stamp = None                 # clock time of the poll that brought the newest frame
        self._frames = 0

    def configure(self, outputs="gyro,quat", interval_ms=2):
        """Run mode: gyro + quaternion every 2 ms (500 Hz). Check mode adds accel. Not saved to the module."""
        self.dev.configure(outputs=outputs, interval_ms=interval_ms, save=False)

    def poll(self):
        """Drain what the serial port holds; returns bytes read."""
        n_total = 0
        for _ in range(64):
            n = self.dev._read_chunk(0.0)
            if not n:
                break
            n_total += n
        f = self.dev._frames
        if f != self._frames:
            self._frames = f
            self.stamp = self.clock()
        return n_total

    def g_imu(self, q):
        R = quat_R(np.asarray(q, float))
        if self.conj:
            R = R.T
        return -R[2, :]

    def sample(self):
        """-> (g_b, w_b, stamp) in the robot frame as tuples, or None before the first gyro + quaternion.
        Plain floats (the loop runs this 200x a second on the K1); same result as R_mount @ g_imu(q)."""
        d = self.dev._data
        if d.quat is None or d.gyro is None:
            return None
        w, x, y, z = d.quat
        s = 1.0 if self.conj else -1.0
        g = (-2.0 * (x * z + s * w * y), -2.0 * (y * z - s * w * x), -(1.0 - 2.0 * (x * x + y * y)))
        R, v = self.Rl, d.gyro
        return (tuple(R[i][0] * g[0] + R[i][1] * g[1] + R[i][2] * g[2] for i in range(3)),
                tuple(R[i][0] * v[0] + R[i][1] * v[1] + R[i][2] * v[2] for i in range(3)), self.stamp)

    def accel(self):
        """Specific force in the robot frame as the module gives it (at rest: 1 g along the robot's up axis; about 0
        in free fall); None without accel output (configure(outputs="gyro,quat,accel"))."""
        a = self.dev._data.accel
        if a is None:
            return None
        R = self.Rl
        return tuple(R[i][0] * a[0] + R[i][1] * a[1] + R[i][2] * a[2] for i in range(3))

    def accel_g(self):
        """Gravity direction from the accelerometer (at rest), robot frame; None without accel output."""
        a = self.dev._data.accel
        if a is None:
            return None
        a = np.asarray(a, float)
        return -(self.R @ a) / max(np.linalg.norm(a), 1e-9)

    def close(self):
        self.dev.close()
