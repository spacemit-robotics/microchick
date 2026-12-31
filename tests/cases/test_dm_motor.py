"""src/microchick/drivers/dm_motor.py against Damiao's DM_CAN.py: identical bytes for MIT / enable / disable / zero
/ register frames,
identical feedback decoding, frame splitting across arbitrary read boundaries and garbage. python
tests/cases/test_dm_motor.py"""

import random
import struct




from vendor.DM_Control_Python import DM_CAN as V
from microchick.drivers import dm_motor as D


class FakeSerial:
    def __init__(self):
        self.is_open, self.out, self.inp = False, [], b""

    def open(self):
        self.is_open = True

    def close(self):
        self.is_open = False

    def write(self, b):
        self.out.append(bytes(b))

    def read_all(self):
        b, self.inp = self.inp, b""
        return b

    def read_available(self):
        return self.read_all()


def fb_frame(can_id, d):
    return bytes([0xAA, 0x11, 0x08]) + struct.pack("<I", can_id) + bytes(d) + b"\x55"


def main():
    rnd = random.Random(1)
    ser = FakeSerial()
    import contextlib
    import io
    with contextlib.redirect_stdout(io.StringIO()):
        vc = V.MotorControl(ser)
    vm = V.Motor(V.DM_Motor_Type.DMH3510, 0x03, 0x13)
    vc.addMotor(vm)
    mine = D.Motor("w", 0x03, 0x13)
    bus = D.MotorBus(ser, [mine])
    n = 0
    for _ in range(2000):
        pmax, vmax, tmax = (
            rnd.choice([12.5, 12.566, 3.1416]),
            rnd.choice([30, 45, 280, 50]),
            rnd.choice([1, 10, 5, 3.5]),
        )
        vc.change_limit_param(V.DM_Motor_Type.DMH3510, pmax, vmax, tmax)
        mine.pmax, mine.vmax, mine.tmax = float(pmax), float(vmax), float(tmax)
        # inside the ranges (DM_CAN does not clamp; outside they differ by design)
        q, dq = rnd.uniform(-pmax, pmax), rnd.uniform(-vmax, vmax)
        kp, kd, tau = rnd.uniform(0, 500), rnd.uniform(0, 5), rnd.uniform(-tmax, tmax)
        ser.out.clear()
        vc.controlMIT(vm, kp, kd, q, dq, tau)
        ref = ser.out[-1]
        ser.out.clear()
        bus.mit(mine, q, dq, kp, kd, tau)
        assert ser.out[-1] == ref, (q, dq, kp, kd, tau, ser.out[-1].hex(), ref.hex())
        # feedback decode
        d = [rnd.randrange(256) for _ in range(8)]
        d[0] = (rnd.choice([0, 1, 8, 13]) << 4) | 0x03
        ser.inp = fb_frame(0x13, d)
        vc.recv()
        ser.inp = fb_frame(0x13, d)
        bus.poll()
        assert abs(mine.q - vm.getPosition()) < 1e-5 * pmax and abs(mine.dq - vm.getVelocity()) < 1e-5 * vmax \
            and abs(mine.tau - vm.getTorque()) < 1e-5 * tmax, (d, mine.q, vm.getPosition())
        assert mine.state == d[0] >> 4 and mine.t_mos == d[6] and mine.t_rotor == d[7]
        n += 1
    # clamping: out of range values hit the ends instead of wrapping
    mine.pmax, mine.vmax, mine.tmax = 12.5, 30.0, 1.0
    ser.out.clear()
    bus.mit(mine, 99.0, -99.0, 900.0, -1.0, 5.0)
    dd = ser.out[-1][21:29]
    assert dd[0:2] == b"\xff\xff" and (dd[2] << 4 | dd[3] >> 4) == 0 and ((dd[3] & 0xF) << 8 | dd[4]) == 4095
    assert (dd[5] << 4 | dd[6] >> 4) == 0 and ((dd[6] & 0xF) << 8 | dd[7]) == 4095
    # control words
    for name, vf, mf in (("enable", vc.enable, bus.enable), ("disable", vc.disable, bus.disable),
                         ("zero", vc.set_zero_position, bus.save_zero)):
        ser.out.clear()
        _sleep, V.sleep = V.sleep, (lambda s: None)
        vf(vm)
        V.sleep = _sleep
        ref = ser.out[-1]
        ser.out.clear()
        mf(mine)
        assert ser.out[-1] == ref, name
    # register request / refresh bytes (DM_CAN private helpers)
    ser.out.clear()
    vc._MotorControl__read_RID_param(vm, 22)
    ref = ser.out[-1]
    ser.out.clear()
    bus.request_reg(mine, 22)
    assert ser.out[-1] == ref
    ser.out.clear()
    vc.refresh_motor_status(vm)
    ref = ser.out[-1]
    ser.out.clear()
    bus.refresh(mine)
    assert ser.out[-1] == ref
    # register answer parsing (float and uint)
    bus._pending = {22}
    ser.inp = fb_frame(0x13, [0x03, 0x00, 0x33, 22] + list(struct.pack("<f", 280.0)))
    bus.poll()
    assert mine.regs[22] == 280.0 and mine.q == mine.q
    bus._pending = {9}
    ser.inp = fb_frame(0x13, [0x03, 0x00, 0x33, 9] + list(struct.pack("<I", 1000)))
    bus.poll()
    assert mine.regs[9] == 1000
    # splitting across read boundaries with garbage in between
    frames = [fb_frame(0x13, [0x13, i, i, 0x80, 0x08, 0x00, 30, 31]) for i in range(50)]
    stream = b"".join(
        bytes([rnd.randrange(256) for _ in range(rnd.randrange(0, 5))]).replace(b"\xaa", b"\x00") + f for f in frames
    )
    got, buf, k = [], b"", 0
    while k < len(stream):
        c = rnd.randrange(1, 40)
        fr, buf = D.split_frames(buf + stream[k:k + c])
        got += fr
        k += c
    assert got == frames, (len(got), len(frames))
    print("DM MOTOR OK: %d MIT frames byte-identical to DM_CAN.py, feedback decode equal, clamping, control words, "
          "registers, %d frames split across random reads" % (n, len(frames)))


if __name__ == "__main__":
    main()
