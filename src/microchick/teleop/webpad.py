"""Web gamepad: a page served by the robot (http://<robot>:8080) plays the gamepad - any phone / laptop on the same
network, no receiver. Two halves in two processes, so the 200 Hz loop never shares its interpreter with a web server:

  serve()  child process at normal priority: the page (webpad.html) + a WebSocket; sends the driver's stick and
           buttons as UDP datagrams to 127.0.0.1 and pushes the runtime's status / event lines to every open page;
  WebPad   in the loop: the Gamepad interface (poll / axis / keys / take_presses / lost) on those datagrams.

calib.json: ports.pad = "web" selects it (microchick-check webpad writes that and the fixed mapping PADMAP).

Safety
- touching the stick is the DEADMAN: finger off = command zero;
- one driver at a time (the first page; another page drives only after its 接管 button, or when the driver page has
  been silent for SEAT_S, e.g. the phone's WiFi dropped and it comes back as a new page); E-STOP works from any page;
- no driver packet for STALE_S: sticks zero, deadman off (balance in place); for LOST_S: .lost, which the controller
  treats like an unplugged gamepad (damp, motors off) and which refuses START. Both times are a choice: the
  page sends 30 packets / s; a locked phone or a hidden tab stops sending.
- button presses travel as counters, so a repeated datagram cannot press twice; a WebPad that starts after the server
  takes the counters it first sees as its baseline (no START out of the past), an E-STOP press always counts.
"""
import base64
import hashlib
import json
import os
import queue
import socket
import struct
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
HTTP_PORT, CMD_PORT, STATUS_PORT = 8080, 47801, 47802
STALE_S, LOST_S = 0.3, 2.0
SEAT_S = 2.5  # Allow one missed 1 s browser ping. This only affects ownership of the page.
AX_VX, AX_WZ = 0, 1                                   # +1 = forward, +1 = turn left
KEY_START, KEY_ESTOP, KEY_DEADMAN, KEY_H_UP, KEY_H_DOWN, KEY_JUMP = 1, 2, 3, 4, 5, 6
BUTTONS = {
    "start": KEY_START,
    "estop": KEY_ESTOP,
    "h_up": KEY_H_UP,
    "h_down": KEY_H_DOWN,
    "jump": KEY_JUMP,
}  # jump: only run.py --jump-key listens (it adds the key to its pad map; PADMAP = calib stays as it is)
PADMAP = {"vx_axis": AX_VX, "vx_sign": 1, "wz_axis": AX_WZ, "wz_sign": 1, "start": KEY_START, "estop": KEY_ESTOP,
          "deadman": KEY_DEADMAN, "h_up": KEY_H_UP, "h_down": KEY_H_DOWN}
LOG_KEEP = 60


def is_web(port_name):
    return str(port_name or "").startswith("web")


def lan_addresses():
    out = []
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("10.255.255.255", 1))               # no packet is sent: picks the outgoing interface
        out.append(s.getsockname()[0])
        s.close()
    except OSError:
        pass
    return out or ["127.0.0.1"]


# ---------------------------------------------------------------------------------------------- the loop's side
class WebPad:
    def __init__(self, spawn=True, http_port=HTTP_PORT, cmd_port=CMD_PORT, status_port=STATUS_PORT,
                 clock=time.monotonic):
        self.clock = clock
        self.rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.rx.bind(("127.0.0.1", cmd_port))
        self.rx.setblocking(False)
        self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.tx.setblocking(False)
        self.status_addr = ("127.0.0.1", status_port)
        self.axes, self.keys, self.pressed = {AX_VX: 0.0, AX_WZ: 0.0}, {}, []
        self.sid, self.counts, self.t_rx = None, {}, None
        self.http_port, self.proc = http_port, None
        self.path = "web:%d" % http_port
        if spawn:
            self.proc = subprocess.Popen(
                [
                    sys.executable,
                    "-m",
                    "microchick.teleop.webpad",
                    "serve",
                    "--http",
                    str(http_port),
                    "--cmd",
                    str(cmd_port),
                    "--status",
                    str(status_port),
                    "--parent",
                    str(os.getpid()),
                ],
                start_new_session=True,
            )
            time.sleep(0.4)
            if self.proc.poll() is not None:
                self.rx.close()
                self.tx.close()
                raise OSError(f"无法启动网页遥控，请检查端口 {http_port} 是否已被占用。")

    def url(self):
        return "http://%s:%d" % (lan_addresses()[0], self.http_port)

    @property
    def lost(self):
        return self.t_rx is None or self.clock() - self.t_rx > LOST_S

    @property
    def stale(self):
        return self.t_rx is None or self.clock() - self.t_rx > STALE_S

    def _take(self, m, now):
        n = m.get("n") or {}
        if m.get("sid") != self.sid:                   # another server: its counters are the new baseline
            self.sid, self.counts = m.get("sid"), {k: int(n.get(k, 0)) for k in BUTTONS}
            if m.get("ev") == "estop":
                self.pressed.append(KEY_ESTOP)
        else:
            for k, code in BUTTONS.items():
                v = int(n.get(k, 0))
                if v > self.counts.get(k, 0):
                    self.counts[k] = v
                    self.pressed.append(code)
        if m.get("live"):
            self.t_rx = now
            self.axes[AX_VX] = max(-1.0, min(1.0, float(m.get("vx", 0.0))))
            self.axes[AX_WZ] = max(-1.0, min(1.0, float(m.get("wz", 0.0))))
            self.keys[KEY_DEADMAN] = 1 if m.get("dm") else 0

    def poll(self):
        n, now = 0, self.clock()
        while True:
            try:
                data = self.rx.recv(2048)
            except (BlockingIOError, InterruptedError):
                break
            except OSError:
                break
            try:
                m = json.loads(data)
                self._take(m, now)
                n += 1
            except (ValueError, TypeError, AttributeError):
                continue
        if self.stale:
            self.axes[AX_VX] = self.axes[AX_WZ] = 0.0
            self.keys[KEY_DEADMAN] = 0
        return n

    def axis(self, code, deadzone=0.08):
        x = float(self.axes.get(code, 0.0))
        return 0.0 if abs(x) < deadzone else max(-1.0, min(1.0, x))

    def take_presses(self):
        p, self.pressed = self.pressed, []
        return p

    def _send(self, obj):
        try:
            self.tx.sendto(json.dumps(obj, separators=(",", ":")).encode(), self.status_addr)
        except OSError:
            pass

    def report(self, **status):
        """Runtime status for the page (state, tilt, cmd, ...); never blocks."""
        status["t"] = "s"
        status["pid"] = os.getpid()
        status["stale"], status["lost"] = self.stale, self.lost
        self._send(status)

    def log(self, line):
        self._send({"t": "l", "line": str(line)[:300]})

    def close(self):
        if self.proc is not None and self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(2)
            except subprocess.TimeoutExpired:
                self.proc.kill()
        for s in (self.rx, self.tx):
            try:
                s.close()
            except OSError:
                pass


# ---------------------------------------------------------------------------------------------- the server's side
def ws_frame(payload, op=1):
    n = len(payload)
    if n < 126:
        head = bytes([0x80 | op, n])
    elif n < 65536:
        head = bytes([0x80 | op, 126]) + struct.pack(">H", n)
    else:
        head = bytes([0x80 | op, 127]) + struct.pack(">Q", n)
    return head + payload


def ws_read(rf, max_bytes=65536):
    """-> (opcode, payload) or None when the peer is gone."""
    h = rf.read(2)
    if len(h) < 2:
        return None
    op, n = h[0] & 0x0F, h[1] & 0x7F
    if n == 126:
        n = struct.unpack(">H", rf.read(2))[0]
    elif n == 127:
        n = struct.unpack(">Q", rf.read(8))[0]
    if n > max_bytes:
        return None
    mask = rf.read(4) if h[1] & 0x80 else b""
    data = rf.read(n)
    if len(data) < n:
        return None
    if mask:
        data = bytes(b ^ mask[i & 3] for i, b in enumerate(data))
    return op, data


def ws_accept(key):
    return base64.b64encode(hashlib.sha1((key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11").encode()).digest()).decode()


class Client:
    """One bounded writer per socket. A blocked viewer must never block telemetry."""
    def __init__(self, conn, addr):
        self.conn, self.addr, self.dead = conn, addr, False
        self.t_last = time.monotonic()
        self.outbox = queue.Queue(maxsize=128)
        threading.Thread(target=self._writer, daemon=True).start()

    def send(self, obj):
        payload = obj if isinstance(obj, str) else json.dumps(obj, separators=(",", ":"))
        self.enqueue(ws_frame(payload.encode()))

    def enqueue(self, frame):
        if not self.dead:
            try:
                self.outbox.put_nowait(frame)
            except queue.Full:
                self.close()

    def close(self):
        self.dead = True
        try:
            self.conn.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        try:
            self.outbox.put_nowait(None)
        except queue.Full:
            pass

    def _writer(self):
        try:
            while not self.dead:
                frame = self.outbox.get()
                if frame is None or self.dead:
                    break
                self.conn.sendall(frame)
        except OSError:
            self.close()


class Hub:
    """The pages, who drives, the button counters; forwards to the loop and back."""

    def __init__(self, cmd_port):
        self.lock = threading.Lock()
        self.clients, self.driver = [], None
        self.sid = "%08x" % int.from_bytes(os.urandom(4), "big")
        self.counts = {k: 0 for k in BUTTONS}
        self.last = (0.0, 0.0, 0)
        self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp.setblocking(False)
        self.cmd_addr = ("127.0.0.1", cmd_port)
        self.logs, self.t_status = [], 0.0

    def forward(self, live, ev=None):
        vx, wz, dm = self.last if live else (0.0, 0.0, 0)
        m = {"sid": self.sid, "live": 1 if live else 0, "vx": vx, "wz": wz, "dm": dm, "n": self.counts}
        if ev:
            m["ev"] = ev
        try:
            self.udp.sendto(json.dumps(m, separators=(",", ":")).encode(), self.cmd_addr)
        except OSError:
            pass

    def roles(self):
        """Call with the lock held; send what it returns after releasing it (a slow page must not hold the lock)."""
        return [(c, {"t": "role", "role": "driver" if c is self.driver else "viewer", "pages": len(self.clients),
                     "taken": self.driver is not None}) for c in self.clients]

    @staticmethod
    def deliver(out):
        for c, m in out:
            c.send(m)

    def add(self, c):
        with self.lock:
            self.clients.append(c)
            if self.driver is None or time.monotonic() - self.driver.t_last > SEAT_S:
                self.driver, self.last = c, (0.0, 0.0, 0)   # free seat, or a driver that vanished without a close
            out = [(c, {"t": "l", "line": line}) for line in self.logs] + self.roles()
        self.deliver(out)

    def remove(self, c):
        with self.lock:
            c.dead = True
            if c in self.clients:
                self.clients.remove(c)
            if self.driver is c:
                self.driver = None                     # nobody is promoted: the loop sees the link go stale
            out = self.roles()
        self.deliver(out)

    def on_msg(self, c, m):
        t = m.get("t")
        c.t_last = time.monotonic()
        if t == "ping":
            c.send({"t": "pong", "ts": m.get("ts")})
            return
        self.deliver(self.route(c, m))

    def route(self, c, m):
        """Update local state and UDP commands. Caller delivers replies outside all locks."""
        t = m.get("t")
        c.t_last = time.monotonic()
        out = []
        with self.lock:
            if t == "c" and c is self.driver:
                def clamp(x):
                    return max(-1.0, min(1.0, float(x)))
                self.last = (clamp(m.get("vx", 0.0)), clamp(m.get("wz", 0.0)), 1 if m.get("dm") else 0)
                self.forward(True)
            elif t == "b" and m.get("k") in BUTTONS:
                k = m["k"]
                if k == "estop" or c is self.driver:
                    self.counts[k] += 1
                    self.forward(c is self.driver, ev=k)
            elif t == "take":
                self.driver, self.last = c, (0.0, 0.0, 0)
                out = self.roles()
        return out

    def on_status(self, m, text):
        """A status / event datagram from the loop (front.py listens here)."""

    def status_loop(self, port):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind(("127.0.0.1", port))
        while True:
            data = s.recv(4096)
            try:
                m = json.loads(data)
            except ValueError:
                continue
            text = data.decode("utf-8", "replace")
            if not isinstance(m, dict) or self.on_status(m, text) is False:
                continue
            with self.lock:
                if m.get("t") == "l":
                    self.logs.append(m.get("line", ""))
                    del self.logs[:-LOG_KEEP]
                clients = list(self.clients)
            for c in clients:
                c.send(text)


def make_handler(hub):
    from http.server import BaseHTTPRequestHandler

    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, fmt, *args):
            pass

        def do_GET(self):
            if self.path.split("?")[0] == "/ws":
                return self.websocket()
            if self.path.split("?")[0] not in ("/", "/index.html"):
                self.send_error(404)
                return
            body = open(os.path.join(HERE, "webpad.html"), "rb").read()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def websocket(self):
            # The pad and /ws share this HTTP server. Check the browser's origin
            # before allocating a client or handing out the driver's seat.
            hosts = self.headers.get_all("Host", [])
            origins = self.headers.get_all("Origin", [])
            if (len(hosts) != 1 or not hosts[0] or len(origins) != 1
                    or origins[0].lower() != "http://" + hosts[0].lower()):
                self.send_error(403, "Same-origin web pad required")
                return
            key = self.headers.get("Sec-WebSocket-Key")
            if not key or "upgrade" not in self.headers.get("Connection", "").lower():
                self.send_error(400)
                return
            self.wfile.write(("HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                              "Sec-WebSocket-Accept: %s\r\n\r\n" % ws_accept(key)).encode())
            self.wfile.flush()
            self.close_connection = True
            self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self.connection.settimeout(3.0)            # a page that stops talking (ping every second) is gone
            c = Client(self.connection, self.client_address)
            hub.add(c)
            try:
                while not c.dead:
                    got = ws_read(self.rfile)
                    if got is None or got[0] == 8:
                        break
                    op, data = got
                    if op == 9:
                        c.enqueue(ws_frame(data, 10))
                    elif op == 1:
                        try:
                            m = json.loads(data)
                        except ValueError:
                            continue
                        if isinstance(m, dict):
                            hub.on_msg(c, m)
            except (OSError, ValueError, struct.error):
                pass
            finally:
                c.close()
                hub.remove(c)

    return Handler


def unrealtime():
    """The server is started from the realtime loop's process: back to the normal scheduler, off the loop's CPU."""
    try:
        os.sched_setscheduler(0, os.SCHED_OTHER, os.sched_param(0))
    except (OSError, AttributeError):
        pass
    try:
        n = os.cpu_count() or 1
        if n > 1:
            os.sched_setaffinity(0, set(range(n - 1)))
    except (OSError, AttributeError):
        pass


def serve(http_port=HTTP_PORT, cmd_port=CMD_PORT, status_port=STATUS_PORT, parent=None):
    from http.server import ThreadingHTTPServer
    unrealtime()
    hub = Hub(cmd_port)
    threading.Thread(target=hub.status_loop, args=(status_port,), daemon=True).start()
    ThreadingHTTPServer.daemon_threads = True
    ThreadingHTTPServer.allow_reuse_address = True
    httpd = ThreadingHTTPServer(("0.0.0.0", http_port), make_handler(hub))
    if parent:
        def watch():                                   # the runtime died without closing us: free the port
            while True:
                time.sleep(1.0)
                if os.getppid() != parent:             # re-parented = the runtime is gone (also while it is a zombie)
                    os._exit(0)
        threading.Thread(target=watch, daemon=True).start()
    httpd.serve_forever()


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=("serve",))
    ap.add_argument("--http", type=int, default=HTTP_PORT)
    ap.add_argument("--cmd", dest="cmd_port", type=int, default=CMD_PORT)
    ap.add_argument("--status", type=int, default=STATUS_PORT)
    ap.add_argument("--parent", type=int, default=None)
    a = ap.parse_args()
    try:
        serve(a.http, a.cmd_port, a.status, a.parent)
    except OSError:
        if a.parent:
            # The parent reports the failure and the appropriate retry command.
            raise SystemExit(1) from None
        raise SystemExit(f"无法启动网页遥控，请检查端口 {a.http} 是否已被占用。") from None
