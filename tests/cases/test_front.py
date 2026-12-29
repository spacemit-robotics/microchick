"""Exercise the single remote with a real supervisor, UDP and a motor-free child."""
import copy
from pathlib import Path
import json
import os
import signal
import socket
import sys
import tempfile
import threading
import time
import urllib.request


from microchick.teleop import front as F, webpad as W


def child(argv):
    p = [int(x) for x in argv[argv.index("--pad-attach") + 1].split(":")]
    pad = W.WebPad(spawn=False, http_port=p[0], cmd_port=p[1], status_port=p[2])
    state, n, stop = "IDLE", dict(start=0, h=0, estop=0), []
    signal.signal(signal.SIGINT, lambda *a: stop.append(1))
    if "--slow-start" in argv:
        time.sleep(1.0)
    while not stop:
        pad.poll()
        for k in pad.take_presses():
            if k == W.KEY_START:
                n["start"] += 1
                state = {"IDLE": "HOLD", "HOLD": "RUN"}.get(state, state)
            elif k == W.KEY_ESTOP:
                n["estop"] += 1
                state = "IDLE"
            elif k in (W.KEY_H_UP, W.KEY_H_DOWN):
                n["h"] += 1
        if "--silent" in argv:
            time.sleep(0.02)
            continue
        pad.report(state=state, tilt=1.0, cmd=[pad.axis(W.AX_VX), pad.axis(W.AX_WZ), 0.133],
                   n=n, pid=os.getpid(), argv=argv)
        time.sleep(0.02)
    open(os.environ["FRONT_TEST_MARK"], "a").write("left by SIGINT %d\n" % os.getpid())


if sys.argv[1:2] == ["child"]:
    child(sys.argv[2:])
    sys.exit(0)

class Page:
    """A page's connection as the hub sees it."""

    def __init__(self, hub):
        self.hub, self.dead, self.t_last, self.got, self.lock = hub, False, time.monotonic(), [], threading.Lock()
        hub.add(self)

    def send(self, obj):
        with self.lock:
            self.got.append(json.loads(obj) if isinstance(obj, str) else obj)

    def msg(self, **m):
        self.hub.on_msg(self, m)

    def last(self, t):
        with self.lock:
            for m in reversed(self.got):
                if m.get("t") == t:
                    return m
        return {}

    def press(self, k):
        self.msg(t="c", vx=0.0, wz=0.0, dm=0)          # the page's 30 packets / s: the loop's side knows the server
        time.sleep(0.08)
        self.msg(t="b", k=k)
        time.sleep(0.12)

    def notes(self):
        with self.lock:
            return [m["text"] for m in self.got if m.get("t") == "note"]


def free_port():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


def wait(cond, secs=12.0):
    t = time.monotonic()
    while time.monotonic() - t < secs:
        if cond():
            return True
        time.sleep(0.05)
    return False


def check_seat():
    """Use a fixed clock to exercise reconnects without starting a controller."""
    from unittest.mock import Mock, patch

    with patch.object(W.socket, "socket") as udp, patch.object(time, "monotonic", return_value=10.0) as clock:
        f = F.Front()
        f.proc = Mock()
        f.proc.poll.return_value = None
        a = Page(f.hub)
        a.msg(t="ping")
        clock.return_value += 1.01
        Page(f.hub)
        assert f.hub.driver is a  # delayed ping during confirmation
        for busy in ("switching", ""):
            f.busy = busy
            clock.return_value = a.t_last + W.SEAT_S - 0.01
            a.msg(t="c", vx=1.0, dm=1)
            clock.return_value += 0.02
            Page(f.hub)
            assert f.hub.driver is a
            assert f.hub.last == (0.0, 0.0, 0)
            udp.return_value.sendto.assert_not_called()
        # No page packets after this point. A real disconnect must still free the seat.
        clock.return_value = a.t_last + W.SEAT_S + 0.01
        b = Page(f.hub)
        assert f.hub.driver is b
        a.msg(t="b", k="estop")
        udp.return_value.sendto.assert_called_once()
        assert json.loads(udp.return_value.sendto.call_args.args[0])["ev"] == "estop"


def check_startup_messages(tmp):
    """Distinguish incomplete calibration from a retryable launch failure."""
    modes = copy.deepcopy(F.MODES)
    missing = Path(tmp) / "no calibration.json"
    modes["ppo"]["args"].extend(["--calib", str(missing)])
    log = Path(tmp) / "custom.log"
    for child, text, manual in (
        (None, "请先运行 microchick-check status 完成标定", True),
        ([sys.executable, "-c", "raise SystemExit(1)"], str(log), False),
    ):
        f = F.Front(modes=modes, child=child, run_log=log, run_pid=Path(tmp) / "test.pid", restart_s=60)
        page = Page(f.hub)
        f.start()
        watcher = threading.Thread(target=f.watch, daemon=True)
        watcher.start()
        try:
            assert wait(lambda: text in page.last("front").get("note", ""))
            assert not f.running() and f.manual_restart == manual
            assert text in f.status()["note"]
            if manual:
                assert f"microchick-check status --calib '{missing}'" in log.read_text()
                assert not missing.exists()
        finally:
            f.stopping = True
            watcher.join(2)
            f.stop()


def main(tmp):
    check_seat()
    check_startup_messages(tmp)
    mark = Path(tmp) / "mark"
    os.environ["FRONT_TEST_MARK"] = str(mark)
    modes = copy.deepcopy(F.MODES)
    http = free_port()
    f = F.Front(ports=(http, 47831, 47832), modes=modes,
                child=[sys.executable, os.path.abspath(__file__), "child"], ctl_port=47850,
                run_log=Path(tmp) / "run.log", run_pid=Path(tmp) / "run.pid", restart_s=0.5)
    f.up(rt=False)
    with f.lock:
        f.start()
    threading.Thread(target=f.watch, daemon=True).start()
    a, b = Page(f.hub), Page(f.hub)

    def ready(name):
        st = a.last("s")
        return (not f.busy and f.idle() and f.mode == name and st.get("pid") == f.proc.pid
                and st["argv"] == modes[name]["args"] + ["--pad-attach", "%d:47831:47832" % http])

    def request(**msg):
        return F.request(msg, port=f.ctl_port)

    try:
        assert wait(lambda: ready("ppo"))
        assert f.hub.driver is a and a.last("front")["hips"]
        assert request(cmd="status")["mode"] == "ppo"
        assert request(cmd="debug", args=["--policy", "bad"]).get("error")
        with urllib.request.urlopen("http://127.0.0.1:%d/" % http, timeout=3) as resp:
            body = resp.read().decode()
        assert 'id="rlWeights"' in body and 'value="v13p4"' in body
        a.press("h_up")
        assert wait(lambda: a.last("s")["n"]["h"] == 1, 2)
        pid = f.proc.pid
        b.msg(t="mode", m="v13p4", confirm=True)
        assert b.notes() and not f.busy
        a.msg(t="mode", m="v13p4")
        assert a.notes() and request(cmd="mode", m="v13p4")["error"]
        args = modes["v13p4"]["args"]
        assert args[2:] == ["--pitch-trim-deg", "2.3", "--vx-lim", "4:1", "--vx-acc", "0.7",
                            "--vx-brake", "1.5", "--a-lat", "2", "--late-wheel-angles", "--yaw-hold", "2"]
        orig, args[1] = args[1], str(mark)
        assert f.set_mode("v13p4", a, True)
        mark.write_text("wrong network")
        assert "校验" in f.set_mode("v13p4", a, True)
        args[1] = orig
        with f.lock:
            f.t_state -= F.STATE_FRESH + 1
            assert f.set_mode("v13p4", a, True)
        assert wait(lambda: ready("ppo")) and f.proc.pid == pid
        a.msg(t="mode", m="bc")
        assert wait(lambda: ready("bc")) and str(pid) in mark.read_text()
        assert not a.last("front")["hips"]
        a.press("h_down")
        assert a.last("s")["n"]["h"] == 0
        a.press("start")
        assert wait(lambda: f.state == "HOLD")
        assert f.set_mode("v13p4", a, True)
        a.press("start")
        assert wait(lambda: f.state == "RUN")
        assert f.set_mode("v13p4", a, True)
        b.msg(t="take")
        assert f.hub.driver is a
        b.press("start")
        b.msg(t="c", vx=1.0, wz=0.0, dm=1)
        time.sleep(0.2)
        assert a.last("s")["n"]["start"] == 2 and a.last("s")["cmd"][0] == 0
        b.msg(t="b", k="estop")
        assert wait(lambda: ready("bc"))
        a.msg(t="mode", m="v13p4", confirm=True)
        assert wait(lambda: ready("v13p4"))
        assert "--jump-key" not in args
        jumps = f.hub.counts["jump"]
        a.msg(t="b", k="jump")
        assert f.hub.counts["jump"] == jumps
        f.proc.kill()
        assert wait(lambda: ready("ppo"))
        modes["lqr"]["args"].append("--slow-start")
        assert not request(cmd="mode", m="lqr")["error"]
        assert wait(lambda: f.mode == "lqr" and f.running() and not f.busy)
        assert f.set_mode("ppo", a)
        assert wait(lambda: ready("lqr"))

        # Simulate a missing default policy on the next boot. Do not touch real weights.
        with f.lock:
            f.busy = "test"
        f.stop()
        orig, modes["ppo"]["args"][1] = modes["ppo"]["args"][1], str(Path(tmp) / "missing")
        with f.lock:
            f.mode, f.busy = "ppo", ""
            f.start()
        assert not f.running() and f.manual_restart
        b.msg(t="take")
        assert f.hub.driver is b
        assert request(cmd="mode", m="v13p4", confirm=True)["error"]
        assert not request(cmd="mode", m="lqr")["error"]
        assert wait(lambda: ready("lqr"))
        modes["ppo"]["args"][1] = orig
        modes["bc"]["args"].append("--silent")
        b.msg(t="mode", m="bc")
        assert wait(lambda: not f.busy and f.mode == "bc" and f.running())
        old = f.proc
        assert f.set_mode("ppo", b)
        assert f.hub.on_status(dict(t="s", pid=old.pid+1, state="IDLE"), "") is False
        with f.lock:
            f.t_start = f.t_state = time.monotonic() - F.SILENT_S - 1
            f.state = "RUN"
            assert f.set_mode("ppo", b)
        assert wait(lambda: not f.busy and not f.running() and f.manual_restart)
        assert old.poll() is not None and f.state is None
        b.msg(t="mode", m="ppo")
        assert wait(lambda: ready("ppo"))
        # Simulate a viewer whose TCP send never returns. Real clients have a bounded writer.
        writing, release = threading.Event(), threading.Event()

        class SlowSocket:
            def sendall(self, data):
                writing.set()
                release.wait(4)

            def shutdown(self, how):
                release.set()

        slow = W.Client(SlowSocket(), None)
        try:
            f.hub.add(slow)
            assert writing.wait(1)
            stamp = f.t_state
            a.msg(t="take")
            assert f.hub.driver is a and wait(lambda: f.t_state > stamp, 1)
            assert not release.is_set()
            for _ in range(140):
                slow.send("slow")
            assert slow.dead
        finally:
            slow.close()
            f.hub.remove(slow)
    finally:
        f.stopping = True
        f.stop()
        f.httpd.shutdown()
        f.httpd.server_close()
    print("FRONT OK")


if __name__ == "__main__":
    with tempfile.TemporaryDirectory(prefix="microchick-front-") as tmp:
        main(tmp)
