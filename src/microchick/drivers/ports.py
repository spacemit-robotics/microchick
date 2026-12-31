"""Serial port of the DM-USB2CAN for dm_motor.MotorBus (write / read_available), real-time helpers for the loop and a
non-blocking console (a stalled SSH terminal must not stall the control loop)."""
import ctypes
import os
import queue
import threading
import time




class SerialPort:
    def __init__(self, path):
        import serial
        self.path = path
        self.s = serial.Serial(path, 921600, timeout=0, write_timeout=0.05)
        self.s.reset_input_buffer()

    def write(self, data):
        self.s.write(data)

    def read_available(self):
        n = self.s.in_waiting
        return self.s.read(n) if n else b""

    def flush(self):
        self.s.flush()

    def close(self):
        self.s.close()


class RawSerial:
    """dm_imu transport (write / read(size, timeout) / close) on pyserial without touching the port settings per
    read."""

    def __init__(self, path):
        import serial
        self.s = serial.Serial(path, 921600, timeout=0, write_timeout=0.05)
        self.s.reset_input_buffer()

    def write(self, data):
        self.s.write(bytes(data))

    def read(self, size, timeout):
        t_end = time.monotonic() + max(timeout, 0.0)
        while True:
            n = self.s.in_waiting
            if n:
                return self.s.read(min(n, size))
            if time.monotonic() >= t_end:
                return b""
            time.sleep(0.0005)

    def close(self):
        self.s.close()


def sleep_until(t, clock=time.monotonic, spin=0.0006):
    """Sleep to `spin` before t, then busy-wait (time.sleep alone wakes 50-100+ us late)."""
    dt = t - clock() - spin
    if dt > 0:
        time.sleep(dt)
    while clock() < t:
        pass


def realtime(cpu=None, prio=50):
    """SCHED_FIFO, optional CPU pinning, mlockall. Returns what worked (needs root)."""
    done = []
    try:
        os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(prio))
        done.append("SCHED_FIFO %d" % prio)
    except (PermissionError, OSError) as e:
        done.append("no SCHED_FIFO (%s)" % e)
    if cpu is not None:
        try:
            os.sched_setaffinity(0, {cpu})
            done.append("cpu %d" % cpu)
        except OSError as e:
            done.append("no affinity (%s)" % e)
    try:
        libc = ctypes.CDLL("libc.so.6", use_errno=True)
        if libc.mlockall(3) == 0:                   # MCL_CURRENT | MCL_FUTURE
            done.append("mlockall")
        else:
            done.append("no mlockall (errno %d)" % ctypes.get_errno())
    except OSError:
        done.append("no libc")
    return done


class Console:
    """say() never blocks: lines go through a queue to a printer thread (and to an event file if given)."""

    def __init__(self, path=None):
        self.q = queue.Queue(maxsize=1000)
        self.f = open(path, "a") if path else None
        self.t = threading.Thread(target=self._run, daemon=True)
        self.t.start()

    def say(self, line):
        try:
            self.q.put_nowait(line)
        except queue.Full:
            pass

    def _run(self):
        while True:
            line = self.q.get()
            if line is None:
                break
            print(line, flush=True)
            if self.f:
                self.f.write(line + "\n")
                self.f.flush()

    def close(self):
        self.q.put(None)
        self.t.join(timeout=2.0)
