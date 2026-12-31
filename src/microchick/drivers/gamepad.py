"""USB gamepad through the Linux evdev interface (/dev/input/eventN), no packages. The K1 kernel has evdev and HID
generic but no joydev / xpad: use a 2.4G pad in DirectInput (D) or Android mode, not XInput (X).
Mapping (state/calib.json "pad"): axis codes for forward speed, turn rate and the button codes for start, e-stop,
height up / down; microchick-check pad prints the codes the pad sends."""
import errno
import fcntl
import os
import struct

EV_KEY, EV_ABS = 0x01, 0x03
EVENT = struct.Struct("llHHi")              # struct input_event on 64-bit Linux (timeval, type, code, value)


def _eviocgabs(code):
    return 0x80184540 + code                 # _IOR('E', 0x40 + code, struct input_absinfo) (24 bytes)


def find_pad():
    """First event device whose name looks like a gamepad and that reports absolute axes."""
    try:
        text = open("/proc/bus/input/devices").read()
    except OSError:
        return None
    for block in text.split("\n\n"):
        name = next(
            (line.split("=", 1)[1].strip('" ') for line in block.splitlines() if line.startswith("N: Name=")), ""
        )
        handlers = next(
            (line.split("=", 1)[1].split() for line in block.splitlines() if line.startswith("H: Handlers=")), []
        )
        ev = next((line.split("=", 1)[1] for line in block.splitlines() if line.startswith("B: EV=")), "0")
        if int(ev, 16) & (1 << EV_ABS) and int(ev, 16) & (1 << EV_KEY):
            low = name.lower()
            if any(
                k in low for k in ("pad", "joy", "game", "controller", "x-box", "xbox", "gamesir", "8bitdo", "betop")
            ) or not any(k in low for k in ("touch", "mouse", "keyboard", "_ts")):
                ev_dev = [h for h in handlers if h.startswith("event")]
                if ev_dev:
                    return "/dev/input/" + ev_dev[0], name
    return None


class Gamepad:
    def __init__(self, path=None):
        if path is None:
            found = find_pad()
            if found is None:
                raise OSError("no gamepad found in /proc/bus/input/devices (receiver plugged in? D / Android mode?)")
            path = found[0]
        self.path = path
        self.fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
        self.axes, self.keys, self.lost = {}, {}, False
        self.pressed = []                    # key codes pressed since the last take_presses()
        self.range = {}

    def axis_range(self, code):
        if code not in self.range:
            buf = bytearray(24)
            try:
                fcntl.ioctl(self.fd, _eviocgabs(code), buf)
                value, lo, hi = struct.unpack("iii", bytes(buf[:12]))
                self.range[code] = (lo, hi)
            except OSError:
                self.range[code] = (-32768, 32767)
        return self.range[code]

    def poll(self):
        """Read all pending events; a removed receiver sets .lost."""
        n = 0
        while True:
            try:
                data = os.read(self.fd, EVENT.size * 64)
            except OSError as e:
                if e.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                    break
                self.lost = True
                break
            if not data:
                self.lost = True
                break
            for k in range(0, len(data) - EVENT.size + 1, EVENT.size):
                _, _, typ, code, value = EVENT.unpack_from(data, k)
                if typ == EV_ABS:
                    self.axes[code] = value
                elif typ == EV_KEY:
                    self.keys[code] = value
                    if value == 1:
                        self.pressed.append(code)
                n += 1
        return n

    def axis(self, code, deadzone=0.08):
        """-1..1 (centre of the reported range = 0)."""
        if code not in self.axes:
            return 0.0
        lo, hi = self.axis_range(code)
        x = (2.0 * (self.axes[code] - lo) / max(hi - lo, 1)) - 1.0
        return 0.0 if abs(x) < deadzone else max(-1.0, min(1.0, x))

    def take_presses(self):
        p, self.pressed = self.pressed, []
        return p

    def close(self):
        os.close(self.fd)
