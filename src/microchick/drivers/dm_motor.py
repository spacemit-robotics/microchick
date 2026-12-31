"""Damiao motors through the DM-USB2CAN (USB CDC serial bridge, /dev/ttyACM*), MIT mode.

Wire format from Damiao's Python example DM_CAN.py (tests/cases/vendor/DM_Control_Python, MIT licence):
  host -> adapter, 30 bytes: 55 AA 1E 03 01 00 00 00 0A 00 00 00 00 | id lo, id hi, 00, 00 | 00 08 00 00 | 8 data | 00
  adapter -> host, 16 bytes: AA, cmd (0x11 = CAN frame received), x, CAN id (4 bytes LE), 8 data, 55
  MIT command (to the motor's slave id): q 16 bit over +-PMAX, dq 12 bit over +-VMAX, kp 12 bit over 0..500,
    kd 12 bit over 0..5, tau 12 bit over +-TMAX
  feedback (from the master id): d0 = slave id low nibble | state << 4, q 16 bit, dq 12, tau 12, d6 T_MOS, d7 T_rotor
  enable / disable / save zero / clear error: FF x7 + FC / FD / FE / FB to the slave id
  registers via id 0x7FF: [id lo, id hi, 0x33 read | 0x55 write | 0xCC refresh, RID, 4 value bytes LE]
PMAX / VMAX / TMAX scale the MIT packing and must equal the motor's own settings, so they are read from the motor
(RID 21-23) before anything is sent. State nibble (Damiao manuals): 0 disabled, 1 enabled, 8 over-voltage,
9 under-voltage, A over-current, B MOS over-temperature, C coil over-temperature, D lost communication, E overload."""
import struct
import time

import numpy as np

HDR = bytes([0x55, 0xAA, 0x1E, 0x03, 0x01, 0x00, 0x00, 0x00, 0x0A, 0x00, 0x00, 0x00, 0x00])
KP_MAX, KD_MAX = 500.0, 5.0
RID_PMAX, RID_VMAX, RID_TMAX, RID_TIMEOUT, RID_CTRL_MODE, RID_MST_ID, RID_ESC_ID = 21, 22, 23, 9, 10, 7, 8
UINT_RIDS = set(range(7, 11)) | set(range(13, 17)) | {35, 36}
STATE = {0: "disabled", 1: "enabled", 8: "over-voltage", 9: "under-voltage", 10: "over-current",
         11: "MOS over-temp", 12: "coil over-temp", 13: "lost comm", 14: "overload"}


def f2u(x, lo, hi, bits):
    """Same rounding as DM_CAN.float_to_uint (truncation), but actually clamped."""
    x = min(max(float(x), lo), hi)
    return int((x - lo) / (hi - lo) * ((1 << bits) - 1))


def u2f(u, lo, hi, bits):
    return u / ((1 << bits) - 1) * (hi - lo) + lo


def can_frame(can_id, data):
    data = bytes(data)
    assert len(data) == 8
    return HDR + bytes([can_id & 0xFF, (can_id >> 8) & 0xFF, 0, 0, 0x00, 0x08, 0x00, 0x00]) + data + b"\x00"


def mit_data(q, dq, kp, kd, tau, pmax, vmax, tmax):
    """f2u inlined (this runs 800x a second on the K1); test_dm_motor checks it against DM_CAN.py."""
    q = min(max(float(q), -pmax), pmax)
    dq = min(max(float(dq), -vmax), vmax)
    kp = min(max(float(kp), 0.0), KP_MAX)
    kd = min(max(float(kd), 0.0), KD_MAX)
    tau = min(max(float(tau), -tmax), tmax)
    qu = int((q + pmax) / (2 * pmax) * 65535)
    dqu = int((dq + vmax) / (2 * vmax) * 4095)
    kpu, kdu = int(kp / KP_MAX * 4095), int(kd / KD_MAX * 4095)
    tu = int((tau + tmax) / (2 * tmax) * 4095)
    return bytes((qu >> 8, qu & 0xFF, dqu >> 4, ((dqu & 0xF) << 4) | (kpu >> 8), kpu & 0xFF,
                  kdu >> 4, ((kdu & 0xF) << 4) | (tu >> 8), tu & 0xFF))


def split_frames(buf):
    """-> (16-byte frames, unparsed tail < 16 bytes): AA .. 55, resyncing byte by byte like DM_CAN.__extract_packets."""
    out, i, n = [], 0, len(buf)
    while i <= n - 16:
        if buf[i] == 0xAA and buf[i + 15] == 0x55:
            out.append(bytes(buf[i:i + 16]))
            i += 16
        else:
            i += 1
    return out, bytes(buf[i:])


class Motor:
    def __init__(self, name, slave_id, master_id):
        assert master_id != 0 and slave_id != master_id, (name, slave_id, master_id)
        self.name, self.slave_id, self.master_id = name, int(slave_id), int(master_id)
        self.pmax = self.vmax = self.tmax = None
        self.q = self.dq = self.tau = 0.0
        self.t_mos = self.t_rotor = 0
        self.state = None
        self.stamp = None          # clock time of the last feedback frame (when it was parsed)
        self.t_send = None         # clock time the command this frame answers was sent; None = not known
        self.sent = []             # send times of the commands not yet answered (oldest first), None = no time
        self.n_fb = 0
        self.regs = {}

    def limits_known(self):
        return None not in (self.pmax, self.vmax, self.tmax)


class MotorBus:
    """port: write(bytes) and read_available() -> bytes (src/microchick/drivers/ports.py: pyserial or the simulator)."""

    def __init__(self, port, motors, clock=time.monotonic):
        self.port, self.clock = port, clock
        self.motors = list(motors)
        self.by_master = {m.master_id: m for m in self.motors}
        self.by_slave = {m.slave_id: m for m in self.motors}
        assert len(self.by_master) == len(self.motors) and len(self.by_slave) == len(self.motors), "duplicate ids"
        assert not set(self.by_master) & set(self.by_slave), "a master id equals a slave id"
        self.buf = b""
        self.n_frames = self.n_unknown = 0
        self._pending = set()            # register ids a read is waiting for

    # ---------------------------------------------------------------- send
    def _send(self, can_id, data):
        self.port.write(can_frame(can_id, data))
        if can_id == 0x7FF:  # refresh (a command sent now): a feedback frame answers it, but sent by the bus
            m = self.by_slave.get(data[0] | data[1] << 8)
            if m is not None and data[2] == 0xCC:
                m.sent.append(None)
        else:
            m = self.by_slave.get(can_id)
            if m is not None:
                m.sent.append(self.clock())
                if len(m.sent) > 64:     # a silent motor: keep the newest (it is tripped on its feedback age anyway)
                    del m.sent[0]

    def mit(self, m, q, dq, kp, kd, tau):
        assert m.limits_known(), m.name
        self._send(m.slave_id, mit_data(q, dq, kp, kd, tau, m.pmax, m.vmax, m.tmax))

    def enable(self, m):
        self._send(m.slave_id, b"\xff" * 7 + b"\xfc")

    def disable(self, m):
        self._send(m.slave_id, b"\xff" * 7 + b"\xfd")

    def clear_error(self, m):
        self._send(m.slave_id, b"\xff" * 7 + b"\xfb")

    def save_zero(self, m):
        self._send(m.slave_id, b"\xff" * 7 + b"\xfe")

    def refresh(self, m):
        self._send(0x7FF, bytes([m.slave_id & 0xFF, m.slave_id >> 8, 0xCC, 0, 0, 0, 0, 0]))

    def request_reg(self, m, rid):
        self._send(0x7FF, bytes([m.slave_id & 0xFF, m.slave_id >> 8, 0x33, rid, 0, 0, 0, 0]))

    # ---------------------------------------------------------------- receive
    def poll(self):
        """Parse everything that has arrived; returns the number of frames."""
        data = self.port.read_available()
        if not data and not self.buf:
            return 0
        frames, self.buf = split_frames(self.buf + data)
        now = self.clock()
        for f in frames:
            self._frame(f, now)
        return len(frames)

    def _frame(self, f, now):
        self.n_frames += 1
        if f[1] != 0x11:
            self.n_unknown += 1
            return
        can_id = f[3] | f[4] << 8 | f[5] << 16 | f[6] << 24
        d = f[7:15]
        if can_id in self.by_master and d[2] in (0x33, 0x55) and (d[0] | d[1] << 8) == self.by_master[can_id].slave_id \
                and d[3] in self._pending:
            m = self.by_master[can_id]
            rid = d[3]
            m.regs[rid] = struct.unpack("<I" if rid in UINT_RIDS else "<f", bytes(d[4:8]))[0]
            self._pending.discard(rid)
            return
        m = self.by_master.get(can_id)
        if m is None and can_id == 0:
            m = self.by_slave.get(d[0] & 0x0F)
        if m is None:
            self.n_unknown += 1
            return
        m.state = d[0] >> 4
        if m.limits_known():
            m.q = u2f(d[1] << 8 | d[2], -m.pmax, m.pmax, 16)
            m.dq = u2f(d[3] << 4 | d[4] >> 4, -m.vmax, m.vmax, 12)
            m.tau = u2f((d[4] & 0xF) << 8 | d[5], -m.tmax, m.tmax, 12)
        m.t_mos, m.t_rotor = d[6], d[7]
        m.stamp = now
        m.t_send = m.sent.pop(0) if m.sent else None  # one reply per command, in order; after losses one off at most
        if len(m.sent) > 8:                                  # back after a silence: start over with the next command
            m.sent = []
        m.n_fb += 1

    def read_reg(self, m, rid, timeout=0.3, sleep=time.sleep):
        self._pending = {rid}
        m.regs.pop(rid, None)
        for _ in range(3):
            self.request_reg(m, rid)
            t_end = self.clock() + timeout
            while self.clock() < t_end:
                self.poll()
                if rid in m.regs:
                    return m.regs[rid]
                sleep(0.002)
        raise TimeoutError("%s: no answer to register %d" % (m.name, rid))

    def read_limits(self, sleep=time.sleep):
        """PMAX / VMAX / TMAX of every motor from the motor itself (fail closed)."""
        for m in self.motors:
            m.pmax = float(self.read_reg(m, RID_PMAX, sleep=sleep))
            m.vmax = float(self.read_reg(m, RID_VMAX, sleep=sleep))
            m.tmax = float(self.read_reg(m, RID_TMAX, sleep=sleep))
            assert all(np.isfinite([m.pmax, m.vmax, m.tmax])) and min(m.pmax, m.vmax, m.tmax) > 0, (
                m.name,
                m.pmax,
                m.vmax,
                m.tmax,
            )
