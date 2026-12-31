"""src/microchick/teleop/webpad.py without hardware: the real server process + WebSocket pages (a tiny client
below) + the WebPad the
loop reads. Runs on the PC and on the K1. Also exercise microchick-check webpad against scripted pages."""
import base64
import json
import os
import socket
import struct
import sys
import threading
import time
import urllib.request



from microchick.teleop import webpad as W

HTTP, CMD, STATUS = 18080, 47811, 47812
FAILS = []


def ok(cond, what):
    print("  %-4s %s" % ("ok" if cond else "FAIL", what))
    if not cond:
        FAILS.append(what)


def handshake(sock, port, origins):
    key = base64.b64encode(os.urandom(16)).decode()
    origin_headers = "".join("Origin: %s\r\n" % origin for origin in origins)
    sock.sendall((f"GET /ws HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\n{origin_headers}"
                  "Upgrade: websocket\r\nConnection: Upgrade\r\n"
                  f"Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n").encode())
    head = bytearray()
    while not head.endswith(b"\r\n\r\n"):
        byte = sock.recv(1)
        assert byte, "incomplete upgrade response"
        head.extend(byte)
    return head, key


class Page:
    """What the browser does: WebSocket handshake, masked text frames out, frames in (collected by a thread)."""

    def __init__(self, port=HTTP):
        self.s = socket.create_connection(("127.0.0.1", port), timeout=3)
        head, key = handshake(self.s, port, [f"http://127.0.0.1:{port}"])
        assert b"101" in head.split(b"\r\n")[0] and W.ws_accept(key).encode() in head, head
        self.got, self.lock = [], threading.Lock()
        self.rf = self.s.makefile("rb")
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        try:
            while True:
                f = W.ws_read(self.rf)
                if f is None:
                    break
                if f[0] == 1:
                    with self.lock:
                        self.got.append(json.loads(f[1]))
        except (OSError, ValueError):
            pass

    def raw(self, payload, op=1):
        mask = os.urandom(4)
        body = bytes(b ^ mask[i & 3] for i, b in enumerate(payload))
        n = len(payload)
        head = bytes([0x80 | op, 0x80 | n]) if n < 126 else bytes([0x80 | op, 0x80 | 126]) + struct.pack(">H", n)
        self.s.sendall(head + mask + body)

    def send(self, **m):
        self.raw(json.dumps(m).encode())

    def take(self, t=None):
        with self.lock:
            out = [m for m in self.got if t is None or m.get("t") == t]
            self.got = [m for m in self.got if not (t is None or m.get("t") == t)]
        return out

    def role(self):
        r = self.take("role")
        return r[-1]["role"] if r else None

    def close(self):
        try:
            self.s.shutdown(socket.SHUT_RDWR)
            self.s.close()
        except OSError:
            pass


def settle(pad, dt=0.08):
    time.sleep(dt)
    return pad.poll()


def main():
    pad = W.WebPad(spawn=True, http_port=HTTP, cmd_port=CMD, status_port=STATUS)
    try:
        html = urllib.request.urlopen("http://127.0.0.1:%d/" % HTTP, timeout=3).read().decode()
        ok("小鸡遥控" in html and "WebSocket" in html, "page served (%d bytes)" % len(html))
        ok(pad.lost and pad.stale, "no page yet: lost")
        local = f"http://127.0.0.1:{HTTP}"
        for origins in ([], ["null"], ["http://other.invalid"], [f"http://127.0.0.1:{HTTP+1}"],
                        [f"https://127.0.0.1:{HTTP}"], [local + ".invalid"], [local, local]):
            with socket.create_connection(("127.0.0.1", HTTP), timeout=3) as sock:
                head, _ = handshake(sock, HTTP, origins)
                ok(head.startswith(b"HTTP/1.1 403 "), f"reject Origin headers {origins}")
        a = Page()
        time.sleep(0.1)
        ok(a.role() == "driver", "first page drives")
        settle(pad)
        ok(pad.lost, "a page that has not sent anything is not a link")
        a.send(t="c", vx=0.5, wz=-0.25, dm=1)
        settle(pad)
        ok(
            abs(pad.axis(W.AX_VX) - 0.5) < 1e-6
            and abs(pad.axis(W.AX_WZ) + 0.25) < 1e-6
            and pad.keys.get(W.KEY_DEADMAN) == 1
            and not pad.lost
            and not pad.stale,
            "stick + deadman arrive: %s" % pad.axes,
        )
        a.send(t="c", vx=0.05, wz=7, dm=1)
        settle(pad)
        ok(pad.axis(W.AX_VX) == 0.0 and pad.axis(W.AX_WZ) == 1.0, "deadzone and clamp")
        pad.take_presses()
        a.send(t="b", k="start")
        settle(pad)
        p1 = pad.take_presses()
        a.send(t="c", vx=0, wz=0, dm=0)
        settle(pad)
        ok(p1 == [W.KEY_START] and pad.take_presses() == [], "START pressed once: %s" % p1)
        a.send(t="b", k="h_up")
        a.send(t="b", k="h_down")
        a.send(t="b", k="h_up")
        settle(pad)
        p = pad.take_presses()
        ok(p == [W.KEY_H_UP, W.KEY_H_DOWN, W.KEY_H_UP], "height presses in order: %s" % p)
        a.send(t="b", k="jump")
        settle(pad)
        p = pad.take_presses()
        ok(
            p == [W.KEY_JUMP] and "jump" not in W.PADMAP,
            "the jump button arrives as its own key (not in the calibrated pad map): %s" % p,
        )

        b = Page()
        time.sleep(0.1)
        ok(b.role() == "viewer" and a.role() == "driver", "second page only watches")
        a.send(t="c", vx=0.4, wz=0, dm=1)
        b.send(t="c", vx=-1, wz=1, dm=1)
        b.send(t="b", k="start")
        settle(pad)
        ok(abs(pad.axis(W.AX_VX) - 0.4) < 1e-6 and pad.take_presses() == [], "viewer's stick and START ignored")
        b.send(t="b", k="estop")
        settle(pad)
        ok(pad.take_presses() == [W.KEY_ESTOP], "viewer's E-STOP counts")

        a.take()
        b.take()
        pad.report(state="RUN", tilt=1.5, cmd=[0.1, 0.0, 0.15], trot=[30, 31, 32, 33], late=0)
        pad.log("12.000 RUN  hello")
        time.sleep(0.15)
        sa, sb = a.take("s"), b.take("s")
        ok(sa and sb and sa[-1]["state"] == "RUN" and sa[-1]["tilt"] == 1.5 and sa[-1]["lost"] is False,
           "status reaches both pages: %s" % (sa[-1] if sa else None))
        ok([m["line"] for m in a.take("l")] == ["12.000 RUN  hello"], "event line reaches the page")
        c3 = Page()
        time.sleep(0.15)
        ok([m["line"] for m in c3.take("l")] == ["12.000 RUN  hello"], "a page that opens later gets the past lines")
        c3.send(t="ping", ts=42)
        time.sleep(0.1)
        ok(c3.take("pong") == [{"t": "pong", "ts": 42}], "ping -> pong")
        c3.raw(b"not json")
        c3.raw(b"[1,2]")
        c3.raw(b'{"t":"b","k":"nope"}')
        c3.raw(b'{"t":"c","vx":"x"}')
        time.sleep(0.1)
        c3.close()

        a.send(t="c", vx=1, wz=1, dm=1)
        settle(pad)
        t0 = time.monotonic()
        ok(pad.axis(W.AX_VX) == 1.0, "driving again after the junk frames")
        b.send(t="ping", ts=1)  # the viewer's page keeps pinging as a real page does (every second);
        time.sleep(W.STALE_S + 0.1)                 # without it b was silent for about the server's 3 s and lost its
        pad.poll()                                  # connection on a slow machine
        ok(pad.axis(W.AX_VX) == 0.0 and pad.axis(W.AX_WZ) == 0.0 and pad.keys.get(W.KEY_DEADMAN) == 0 and not pad.lost,
           "silent %.2f s: sticks zero, deadman off, not lost yet" % (time.monotonic() - t0))
        b.send(t="ping", ts=2)
        time.sleep(W.LOST_S - W.STALE_S + 0.1)
        pad.poll()
        ok(pad.lost, "silent %.2f s: lost" % (time.monotonic() - t0))
        b.send(t="b", k="estop")
        settle(pad)
        ok(pad.take_presses() == [W.KEY_ESTOP] and pad.lost, "an E-STOP from a viewer does not revive the link")
        a.send(t="c", vx=0, wz=0, dm=0)
        settle(pad)
        ok(not pad.lost, "link back with the driver's next packet")

        a.take()
        b.take()
        b.send(t="take")
        time.sleep(0.1)
        ok(b.role() == "driver" and a.role() == "viewer", "take over")
        a.send(t="c", vx=1, wz=0, dm=1)
        b.send(t="c", vx=-0.6, wz=0, dm=1)
        settle(pad)
        ok(abs(pad.axis(W.AX_VX) + 0.6) < 1e-6, "the new driver's stick counts, the old one's does not")
        b.close()
        time.sleep(0.2)
        r = a.take("role")
        ok(r and r[-1]["role"] == "viewer" and r[-1]["taken"] is False, "driver gone: nobody is promoted")
        time.sleep(W.STALE_S + 0.1)
        pad.poll()
        ok(pad.axis(W.AX_VX) == 0.0 and pad.keys.get(W.KEY_DEADMAN) == 0, "driver gone: sticks zero")
        d = Page()
        time.sleep(0.1)
        ok(d.role() == "driver", "a new page takes the free seat")
        d.send(t="c", vx=0, wz=0, dm=0)
        e = Page()
        time.sleep(0.1)
        ok(e.role() == "viewer", "a live driver keeps the seat")
        e.close()
        time.sleep(W.SEAT_S + 0.2)                  # d says nothing more, without closing (WiFi drop)
        f = Page()
        time.sleep(0.1)
        ok(
            f.role() == "driver",
            "driver silent %.1f s: the next page gets the seat (reconnect after a WiFi drop)" % (W.SEAT_S + 0.3),
        )
        d.send(t="c", vx=1, wz=0, dm=1)
        f.send(t="c", vx=0.3, wz=0, dm=1)
        settle(pad)
        ok(abs(pad.axis(W.AX_VX) - 0.3) < 1e-6, "the page that lost the seat cannot drive")
        d.close()
        a.close()
        f.close()
        time.sleep(0.1)

        # a WebPad that meets a server with a history: no presses out of the past, but an E-STOP in flight counts
        u = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        pad.take_presses()
        for m in (
            {
                "sid": "other",
                "live": 1,
                "vx": 0,
                "wz": 0,
                "dm": 0,
                "n": {"start": 5, "estop": 2, "h_up": 1, "h_down": 0},
            },
            {
                "sid": "other",
                "live": 1,
                "vx": 0,
                "wz": 0,
                "dm": 0,
                "n": {"start": 5, "estop": 2, "h_up": 1, "h_down": 0},
            },
        ):
            u.sendto(json.dumps(m).encode(), ("127.0.0.1", CMD))
        settle(pad)
        ok(pad.take_presses() == [], "another server's old counters press nothing")
        u.sendto(
            json.dumps({"sid": "third", "live": 0, "n": {"start": 9, "estop": 4}, "ev": "estop"}).encode(),
            ("127.0.0.1", CMD),
        )
        u.sendto(b"junk", ("127.0.0.1", CMD))
        u.sendto(
            json.dumps({"sid": "third", "live": 1, "vx": 0, "wz": 0, "dm": 0, "n": {"start": 10, "estop": 4}}).encode(),
            ("127.0.0.1", CMD),
        )
        settle(pad)
        p = pad.take_presses()
        ok(p == [W.KEY_ESTOP, W.KEY_START], "first datagram = an E-STOP press counts; later START counts once: %s" % p)
        u.close()

        check_step(pad)
    finally:
        proc = pad.proc
        pad.close()
    ok(proc.poll() is not None, "server process ended with the pad")
    s = socket.socket()
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)   # as the server binds (old connections in TIME_WAIT)
    try:
        s.bind(("0.0.0.0", HTTP))
        ok(True, "port free again")
    except OSError as e:
        ok(False, "port free again (%s)" % e)
    s.close()
    orphan_check()


def check_step(pad):
    """microchick-check webpad: marks the pad step only when every control has been seen; times out otherwise."""
    from microchick.calibration import calib as CAL
    from microchick.calibration import check
    c = CAL.load(path="/nonexistent")
    said = []
    try:
        check.cmd_webpad(c, timeout=0.6, say=said.append, pad=pad)
        ok(False, "check: nothing pressed -> must fail")
    except RuntimeError as e:
        ok("未检测到" in str(e) and "急停" in str(e) and "pad" not in c.get("done", {}),
           "check: timeout lists missing controls in Chinese and leaves calibration incomplete")
    c = CAL.load(path="/nonexistent")
    pg = Page()
    time.sleep(0.1)

    def play():
        for vx, wz in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            for _ in range(4):
                pg.send(t="c", vx=vx, wz=wz, dm=1)
                time.sleep(0.03)
        for _ in range(4):
            pg.send(t="c", vx=0, wz=0, dm=0)
            time.sleep(0.03)
        for k in ("start", "estop", "h_up", "h_down"):
            pg.send(t="b", k=k)
            time.sleep(0.05)
        for _ in range(20):
            pg.send(t="c", vx=0, wz=0, dm=0)
            time.sleep(0.03)

    th = threading.Thread(target=play, daemon=True)
    th.start()
    c = check.cmd_webpad(c, timeout=10, say=said.append, pad=pad)
    th.join()
    time.sleep(0.2)
    lines = [m["line"] for m in pg.take("l") if "✓" in m["line"]]  # without the backlog of older lines
    ok(
        c["ports"]["pad"] == "web"
        and c["pad"] == W.PADMAP
        and "pad" in c["done"]
        and not [m for m in CAL.missing(c) if "pad" in m],
        "check: all nine controls seen -> mapping written, step marked",
    )
    ok(len(lines) == 9 and "全部通过" in lines[-1], "check: the page was told each tick (%d lines)" % len(lines))
    ok("长按上电" in said[-10] and said[-9:] == lines, "the terminal and browser show the same instructions")
    st = pg.take("s")
    ok(st and st[-1]["state"] == "CHECK", "check: page shows the CHECK state")
    pg.close()


def orphan_check():
    """A server whose parent is gone leaves by itself (so a crashed run.py does not block the port)."""
    import subprocess
    code = ("import subprocess, sys, os, time\n"
            "p = subprocess.Popen([sys.executable, %r, 'serve', '--http', '%d', '--cmd', '%d', '--status', '%d', "
            "'--parent', str(os.getpid())], start_new_session=True)\nprint(p.pid, flush=True)\ntime.sleep(0.8)\n"
            % (W.__file__, HTTP + 1, CMD + 2, STATUS + 2))
    out = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, timeout=10)
    pid = int(out.stdout.split()[0])
    gone = False
    for _ in range(40):
        time.sleep(0.1)
        try:
            os.kill(pid, 0)
        except OSError:
            gone = True
            break
    ok(gone, "orphaned server exits within 4 s")
    if not gone:
        os.kill(pid, 9)


if __name__ == "__main__":
    main()
    print("WEBPAD OK" if not FAILS else "FAILED %s" % FAILS)
    sys.exit(1 if FAILS else 0)
