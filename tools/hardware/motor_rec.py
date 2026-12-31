"""Read-only recorder: positions of the four motors at ~50 Hz by refresh requests (motors stay disabled).
usage: motor_rec.py OUT.csv [SECONDS]; stops early when /tmp/motor_rec.stop exists."""
import os
import sys
import time

from microchick.control import onethread  # noqa: F401
from microchick.drivers import dm_motor as dm
from microchick.drivers import ports
from microchick.control import config as C
out, secs = sys.argv[1], float(sys.argv[2]) if len(sys.argv) > 2 else 600.0
bus = dm.MotorBus(ports.SerialPort(os.environ["MICROCHICK_CAN"]), [dm.Motor(n, s, m) for n, s, m in C.MOTORS])
bus.read_limits()
if os.path.exists("/tmp/motor_rec.stop"):
    os.remove("/tmp/motor_rec.stop")
t0 = time.monotonic()
n = 0
with open(out, "w") as f:
    f.write("t," + ",".join(m.name for m in bus.motors) + ",states\n")
    while time.monotonic() - t0 < secs and not os.path.exists("/tmp/motor_rec.stop"):
        for m in bus.motors:
            bus.refresh(m)
        time.sleep(0.018)
        bus.poll()
        f.write(
            "%.3f,%s,%s\n"
            % (
                time.monotonic() - t0,
                ",".join("%.4f" % m.q for m in bus.motors),
                "".join(str(m.state) for m in bus.motors),
            )
        )
        n += 1
        if n % 50 == 0:
            f.flush()
print("recorded %d rows in %.1f s" % (n, time.monotonic() - t0))
