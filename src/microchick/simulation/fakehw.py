"""Fake hardware behind the same byte interfaces as the real devices, physics-agnostic (no MuJoCo):
  FakeCanBus   = DM-USB2CAN + four Damiao motors (MIT mode, registers, enable / disable / zero, comm timeout)
  SimImu       = DM-IMU-L1 (Damiao's own VirtualIMU with its configure / ack handling, data from the world)
  FakePad      = gamepad with the Gamepad interface
  VClock       = virtual clock
The world object gives joint / body state and takes torques: src/microchick/simulation/backend.py (MuJoCo) or StaticWorld (timing
bench on the K1). Mounting (motor sign / zero offset, IMU rotation / quaternion convention) is the hidden truth that
state/calib.json has to match."""
import heapq
import math
import struct

import numpy as np



from dm_imu.sim import VirtualIMU

from microchick.drivers import dm_motor as dm
from microchick.policy import spec

TIMEOUT_UNIT_S = 50e-6      # measured on the real H3510 (tools/hardware/timeout_test.py): 1000 -> 50 ms, 2000 -> 100 ms
J3507_TPK = spec.P.J3507["tpk"]


class VClock:
    def __init__(self, t=0.0):
        self.t = float(t)

    def __call__(self):
        return self.t


def R_quat(R):
    """Rotation matrix -> quaternion (w, x, y, z), w >= 0."""
    t = np.trace(R)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        q = [0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s]
    else:
        i = int(np.argmax(np.diag(R)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = math.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k]) * 2
        q = [0.0] * 4
        q[0] = (R[k, j] - R[j, k]) / s
        q[1 + i] = 0.25 * s
        q[1 + j] = (R[j, i] + R[i, j]) / s
        q[1 + k] = (R[k, i] + R[i, k]) / s
    q = np.array(q)
    return q if q[0] >= 0 else -q


class FakeMotor:
    def __init__(self, name, slave_id, master_id, kind, sign=1, offset=0.0, limits=None, timeout_reg=1000,
                 temps=(32, 30)):
        self.name, self.slave_id, self.master_id, self.kind = name, slave_id, master_id, kind
        self.sign, self.offset = sign, offset
        pmax, vmax, tmax = limits or ((12.5, 50.0, 5.0) if kind == "hip" else (12.5, 280.0, 1.0))
        self.regs = {dm.RID_PMAX: pmax, dm.RID_VMAX: vmax, dm.RID_TMAX: tmax, dm.RID_TIMEOUT: timeout_reg,
                     dm.RID_CTRL_MODE: 1, dm.RID_MST_ID: master_id, dm.RID_ESC_ID: slave_id}
        self.enabled, self.fault = False, 0
        self.cmd = (0.0, 0.0, 0.0, 0.0, 0.0)       # q, dq, kp, kd, tau in motor frame
        self.t_last = None
        self.tau_m = 0.0
        self.temps = list(temps)                     # MOS, rotor
        self.silent = False                          # injected: no CAN replies
        self.n_cmd = 0
        # Optional first-order filters for drive torque and derivative feedback.
        # Zero time constants select the ideal drive model.
        self.tau_lp = self.vel_lp = 0.0
        self._t_prev, self._tau_f, self._dq_f = None, 0.0, 0.0

    @property
    def limits(self):
        return self.regs[dm.RID_PMAX], self.regs[dm.RID_VMAX], self.regs[dm.RID_TMAX]

    def state(self):
        return self.fault or (1 if self.enabled else 0)

    def to_motor(self, q, dq):
        pmax = self.limits[0]
        qm = self.sign * (q - self.offset)
        qm = (qm + pmax) % (2 * pmax) - pmax          # 16-bit position wraps (only the wheels get there)
        return qm, self.sign * dq

    def feedback(self, q, dq):
        pmax, vmax, tmax = self.limits
        qm, dqm = self.to_motor(q, dq)
        qu, du, tu = dm.f2u(qm, -pmax, pmax, 16), dm.f2u(dqm, -vmax, vmax, 12), dm.f2u(self.tau_m, -tmax, tmax, 12)
        return bytes([(self.slave_id & 0x0F) | (self.state() << 4), qu >> 8, qu & 0xFF, du >> 4,
                      ((du & 0xF) << 4) | (tu >> 8), tu & 0xFF, int(self.temps[0]), int(self.temps[1])])

    def torque(self, t, q, dq):
        """Joint-frame torque the motor puts out now (MIT law in the motor frame, then the physical limits)."""
        to = self.regs[dm.RID_TIMEOUT] * TIMEOUT_UNIT_S
        if self.enabled and to > 0 and self.t_last is not None and t - self.t_last > to:
            self.enabled, self.fault = False, 13
        dt = 0.0 if self._t_prev is None else max(0.0, t - self._t_prev)
        self._t_prev = t
        if not self.enabled or self.fault:
            self.tau_m = self._tau_f = 0.0
            return 0.0
        qm, dqm = self.to_motor(q, dq)
        self._dq_f = dqm if not self.vel_lp else self._dq_f + min(1.0, dt / self.vel_lp) * (dqm - self._dq_f)
        q_t, dq_t, kp, kd, tau_ff = self.cmd
        tau = kp * (q_t - qm) + kd * (dq_t - self._dq_f) + tau_ff
        if self.tau_lp:
            self._tau_f += min(1.0, dt / self.tau_lp) * (tau - self._tau_f)
            tau = self._tau_f
        tmax = self.limits[2]
        if self.kind == "hip":
            peak = J3507_TPK
            tau = min(max(tau, -peak), peak)
        else:
            tau = float(spec.wheel_cap(np.array(tau), np.array(dqm)))
        self.tau_m = min(max(tau, -tmax), tmax)
        return self.sign * self.tau_m


class FakeCanBus:
    """write(bytes) / read_available() like the serial port of the DM-USB2CAN. Commands reach the motors d_cmd after
    write() (USB + CAN + the host's own compute time), replies reach the host d_fb after that."""

    def __init__(self, motors, world, clock, d_cmd=0.002, d_fb=0.001, jitter=0.0, rng=None):
        self.motors = {m.slave_id: m for m in motors}
        self.by_name = {m.name: m for m in motors}
        self.world, self.clock = world, clock
        self.d_cmd, self.d_fb, self.jitter = d_cmd, d_fb, jitter
        self.rng = rng or np.random.default_rng(0)
        self.rx = b""
        self.inbox, self.outbox, self.seq = [], [], 0
        self.n_written = 0

    def _lag(self, d):
        return d + (self.rng.uniform(0, self.jitter) if self.jitter else 0.0)

    def write(self, data):
        self.rx += bytes(data)
        now = self.clock()
        while len(self.rx) >= 30:
            i = self.rx.find(dm.HDR[:4])
            if i < 0:
                self.rx = self.rx[-3:]
                break
            if len(self.rx) - i < 30:
                self.rx = self.rx[i:]
                break
            f, self.rx = self.rx[i:i + 30], self.rx[i + 30:]
            assert f[:13] == dm.HDR and f[18] == 8 and f[29] == 0, f.hex()
            self.seq += 1
            self.n_written += 1
            heapq.heappush(self.inbox, (now + self._lag(self.d_cmd), self.seq, f[13] | f[14] << 8, f[21:29]))

    def _reply(self, t, can_id, data):
        self.seq += 1
        frame = bytes([0xAA, 0x11, 0x08]) + struct.pack("<I", can_id) + bytes(data) + b"\x55"
        heapq.heappush(self.outbox, (t + self._lag(self.d_fb), self.seq, frame))

    def service(self, t):
        """Deliver the commands that have reached the motors by time t."""
        while self.inbox and self.inbox[0][0] <= t:
            ta, _, can_id, d = heapq.heappop(self.inbox)
            if can_id == 0x7FF:
                m = self.motors.get(d[0] | d[1] << 8)
                if m is None or m.silent:
                    continue
                rid = d[3]
                if d[2] == 0xCC:
                    self._reply(ta, m.master_id, m.feedback(*self.world.joint(m.name)))
                elif d[2] in (0x33, 0x55) and rid in m.regs:
                    if d[2] == 0x55:
                        m.regs[rid] = struct.unpack("<I" if rid in dm.UINT_RIDS else "<f", bytes(d[4:8]))[0]
                    v = m.regs[rid]
                    val = struct.pack("<I", int(v)) if rid in dm.UINT_RIDS else struct.pack("<f", float(v))
                    self._reply(ta, m.master_id, bytes([d[0], d[1], d[2], rid]) + val)
                continue
            m = self.motors.get(can_id)
            if m is None:
                continue
            if d[:7] == b"\xff" * 7 and d[7] in (0xFB, 0xFC, 0xFD, 0xFE):
                if d[7] == 0xFC and not m.fault:
                    m.enabled, m.t_last = True, ta
                elif d[7] == 0xFD:
                    m.enabled = False
                elif d[7] == 0xFB:
                    m.fault = 0
                elif d[7] == 0xFE:
                    q, _ = self.world.joint(m.name)
                    m.offset = q
            else:
                pmax, vmax, tmax = m.limits
                qu, dqu = d[0] << 8 | d[1], d[2] << 4 | d[3] >> 4
                kpu, kdu, tu = (d[3] & 0xF) << 8 | d[4], d[5] << 4 | d[6] >> 4, (d[6] & 0xF) << 8 | d[7]
                if m.enabled:
                    m.cmd = (dm.u2f(qu, -pmax, pmax, 16), dm.u2f(dqu, -vmax, vmax, 12), dm.u2f(kpu, 0, dm.KP_MAX, 12),
                             dm.u2f(kdu, 0, dm.KD_MAX, 12), dm.u2f(tu, -tmax, tmax, 12))
                    m.t_last = ta
                    m.n_cmd += 1
            if not m.silent:
                self._reply(ta, m.master_id, m.feedback(*self.world.joint(m.name)))

    def torques(self, t):
        self.service(t)
        return {name: m.torque(t, *self.world.joint(name)) for name, m in self.by_name.items()}

    def read_available(self):
        now = self.clock()
        self.service(now)
        out = []
        while self.outbox and self.outbox[0][0] <= now:
            out.append(heapq.heappop(self.outbox)[2])
        return b"".join(out)


class SimImu(VirtualIMU):
    """Damiao's VirtualIMU (command / ack handling as the real module) with the data taken from the world:
    q_imu->world = Rz(yaw0) R_body R_mount, gyro / accel in the IMU frame. Frames reach the host `delay` after the
    sample; acks immediately (configuration happens before the loop)."""

    def __init__(self, world, clock, R_mount=None, quat_conj=False, delay=0.0015, yaw0=0.7, gyro_bias=(0, 0, 0)):
        super().__init__(streaming=False, interval_ms=1)
        self.world, self.clock, self.delay = world, clock, delay
        self.Rm = np.eye(3) if R_mount is None else np.asarray(R_mount, float)
        self.conj = quat_conj
        c, s = math.cos(yaw0), math.sin(yaw0)
        self.Rz = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        self.gyro_bias = np.asarray(gyro_bias, float)
        self.out, self.seq = [], 0         # heap (t_ready, seq, bytes): an ack is not stuck behind a delayed frame
        self._emitting = False
        self.dead = False                 # injected: no more data frames (cable out)
        self.next_t = None
        self.n_emit = 0

    def _enqueue(self, data):
        if data:
            self.seq += 1
            heapq.heappush(self.out, (self.clock() + (self.delay if self._emitting else 0.0), self.seq, data))

    def emit_due(self, t):
        """Produce the frames due up to time t (period = the module's configured interval)."""
        period = max(self.interval_ms, 1) / 1000.0
        if self.next_t is None:
            self.next_t = t
        while self.next_t <= t + 1e-12:
            if not self.dead:
                self._emitting = True
                try:
                    self.pump()
                finally:
                    self._emitting = False
                self.n_emit += 1
            self.next_t += period

    def read_output(self, size, timeout):
        now = self.clock()
        self.emit_due(now)
        chunks, n = [], 0
        while self.out and self.out[0][0] <= now and n < size:
            d = heapq.heappop(self.out)[2]
            chunks.append(d)
            n += len(d)
        return b"".join(chunks)

    def _sample(self, now):
        Rb, w_b, a_w = self.world.body()
        Ri = self.Rz @ Rb @ self.Rm
        gyro = self.Rm.T @ np.asarray(w_b, float) + self.gyro_bias
        accel = Ri.T @ (self.Rz @ np.asarray(a_w, float) + np.array([0.0, 0.0, 9.80665]))
        q = R_quat(Ri)
        if self.conj:
            q = q * np.array([1, -1, -1, -1])
        roll = math.degrees(math.atan2(Ri[2, 1], Ri[2, 2]))
        pitch = math.degrees(math.asin(max(-1.0, min(1.0, -Ri[2, 0]))))
        yaw = math.degrees(math.atan2(Ri[1, 0], Ri[0, 0]))
        return tuple(accel), tuple(gyro), (roll, pitch, yaw), tuple(q)


class ImuLink:
    """Transport for dm_imu.ImuUSB (write / read / close) on a SimImu."""

    def __init__(self, dev):
        self.dev, self.closed = dev, False

    def write(self, data):
        self.dev.feed(bytes(data))

    def read(self, size, timeout):
        return b"" if self.closed else self.dev.read_output(size, timeout)

    def close(self):
        self.closed = True


class FakePad:
    """Gamepad interface for the simulator / bench: the test script sets sticks and presses buttons."""

    def __init__(self):
        self.axes, self.keys, self.pressed, self.lost = {}, {}, [], False

    def set_axis(self, code, x):
        self.axes[code] = x

    def press(self, code):
        self.pressed.append(code)

    def hold(self, code, down=True):
        self.keys[code] = 1 if down else 0

    def poll(self):
        return 0

    def axis(self, code, deadzone=0.08):
        x = float(self.axes.get(code, 0.0))
        return 0.0 if abs(x) < deadzone else max(-1.0, min(1.0, x))

    def take_presses(self):
        p, self.pressed = self.pressed, []
        return p

    def close(self):
        pass


class StaticWorld:
    """Robot standing still and upright (timing bench without physics)."""

    def joint(self, name):
        return 0.0, 0.0

    def body(self):
        return np.eye(3), np.zeros(3), np.zeros(3)
