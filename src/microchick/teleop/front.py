"""Single-page robot remote. Run microchick serve, status or mode <name>."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import threading
import time

from microchick.calibration import calib
from microchick.control.config import FAST_POLICIES
from microchick.paths import ROOT, STATE
from microchick.teleop import webpad

CTL_PORT = 47820
PORTS = (8080, 47801, 47802)
RL = os.path.join(ROOT, "models")
DEFAULT = "ppo"
FAST = "v13p4"
MODES = {
    "ppo": dict(label="RL · v9a", hips=True, args=[
        "--policy", os.path.join(RL, "v9a/policy.npz"), "--pitch-trim-deg", "2.3", "--jump-key", "10"]),
    FAST: dict(label="RL · v13p4 · 4 m/s", hips=True, args=[
        "--policy", os.path.join(RL, "v13p4/policy.npz"), "--pitch-trim-deg", "2.3",
        "--vx-lim", "4:1", "--vx-acc", "0.7", "--vx-brake", "1.5", "--a-lat", "2",
        "--late-wheel-angles", "--yaw-hold", "2"]),
    "bc": dict(label="模仿学习", hips=False, args=[
        "--policy", os.path.join(RL, "v10bc/policy.npz"), "--pitch-trim-deg", "2.3", "--hip-scale", "0"]),
    "lqr": dict(label="LQR", hips=False, args=[
        "--lqr", os.path.join(ROOT, "config/lqr/skeleton-robot-firm.json"), "--lqr-fric", "0.011:0.004:2:0.6:1.0"]),
}
RUN_LOG, RUN_PID = os.path.join(STATE, "front.log"), os.path.join(STATE, "front.pid")
STATE_FRESH = 1.5
SILENT_S = 15.0
STOP_S = 10.0
RESTART_S, RESTART_SLOW_S = 3.0, 30.0


def preflight(mode, args):
    """Reject missing files before interrupting a working controller."""
    asset = Path(args[1])
    if not asset.is_file():
        return "缺少 " + asset.parent.name + "/" + asset.name
    if mode == FAST and hashlib.sha256(asset.read_bytes()).hexdigest() not in FAST_POLICIES:
        return "v13p4 权重校验失败，已拒绝切换"
    return ""


class FrontHub(webpad.Hub):
    def __init__(self, front):
        super().__init__(front.ports[1])
        self.front = front

    def add(self, c):
        super().add(c)
        c.send(self.front.info())

    def on_msg(self, c, m):
        t, f = m.get("t"), self.front
        if t == "b" and m.get("k") == "estop":
            return super().on_msg(c, m)
        if t == "ping":
            return super().on_msg(c, m)
        # A connected driver can still be sending while the new process starts.
        # Refresh only page ownership here. Motor activity requires a routed command.
        if t in ("c", "mode") or (t == "b" and m.get("k") in webpad.BUTTONS):
            with self.lock:
                c.t_last = time.monotonic()
        if t == "mode":
            error = f.set_mode(m.get("m"), c, m.get("confirm") is True)
        else:
            error, replies = "", []
            with f.lock:
                if f.busy or f.stopping:
                    return
                if t == "take":
                    if f.running() and not f.idle():
                        error = "待机后才能接管"
                elif not f.fresh():
                    return
                elif t == "b" and m.get("k") in ("h_up", "h_down") and not f.hips_free():
                    return
                elif t == "b" and m.get("k") == "jump" and f.mode != DEFAULT:
                    return
                if not error:
                    replies = self.route(c, m)
            self.deliver(replies)
        if error:
            c.send({"t": "note", "text": error})

    def on_status(self, m, text):
        if m.get("t") == "s":
            with self.front.lock:
                f = self.front
                if not f.running() or m.get("pid") != f.proc.pid:
                    return False
                f.state, f.t_state = m.get("state"), time.monotonic()


class Front:
    def __init__(self, ports=PORTS, modes=MODES, child=None, ctl_port=CTL_PORT, run_log=RUN_LOG,
                 run_pid=RUN_PID, restart_s=RESTART_S):
        self.ports, self.modes, self.ctl_port = ports, modes, ctl_port
        self.child = child or [sys.executable, "-m", "microchick.control.run"]
        self.run_log, self.run_pid, self.restart_s = run_log, run_pid, restart_s
        self.lock = threading.RLock()
        self.mode = DEFAULT
        self.proc, self.state, self.t_state, self.t_start = None, None, 0.0, 0.0
        self.busy, self.note = "", ""
        self.t_exit, self.quick = None, 0
        self.stopping = False
        self.manual_restart = False
        self.hub = FrontHub(self)

    def running(self):
        return self.proc is not None and self.proc.poll() is None

    def fresh(self):
        return self.running() and self.t_state > 0 and time.monotonic() - self.t_state < STATE_FRESH

    def idle(self):
        return self.fresh() and self.state == "IDLE"

    def hips_free(self):
        return self.modes[self.mode]["hips"]

    def info(self):
        with self.lock:
            return dict(t="front", mode=self.mode, busy=self.busy, note=self.note,
                        hips=self.hips_free(), running=self.running())

    def push(self):
        with self.hub.lock:
            clients = list(self.hub.clients)
        msg = self.info()
        for c in clients:
            c.send(msg)

    def say(self, text):
        print(time.strftime("%H:%M:%S"), "front:", text, flush=True)

    def start(self):
        if self.stopping:
            return
        args = self.modes[self.mode]["args"]
        if not Path(args[1]).is_file():
            self.note = "找不到 " + Path(args[1]).parent.name + "/" + Path(args[1]).name + "，可切换其他策略"
            self.manual_restart = True
            return
        cmd = self.child + list(args) + ["--pad-attach", "%d:%d:%d" % self.ports]
        self.state, self.t_state = None, 0.0
        Path(self.run_log).parent.mkdir(parents=True, exist_ok=True)
        with open(self.run_log, "w") as log:
            self.proc = subprocess.Popen(cmd, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT,
                                         stdin=subprocess.DEVNULL, start_new_session=True)
        Path(self.run_pid).write_text("%d\n" % self.proc.pid)
        self.t_start = time.monotonic()
        self.say("started pid %d: %s" % (self.proc.pid, " ".join(args)))

    def stop(self):
        """Stop the program: SIGINT = its own way out, motors off first."""
        with self.lock:
            p = self.proc
        if p is None:
            return
        for sig, wait in ((signal.SIGINT, STOP_S), (signal.SIGTERM, 3.0), (signal.SIGKILL, 3.0)):
            if p.poll() is not None:
                break
            try:
                p.send_signal(sig)
            except OSError:
                break
            try:
                p.wait(wait)
            except subprocess.TimeoutExpired:
                self.say("program %d still there %.0f s after signal %d" % (p.pid, wait, sig))
        if p.poll() is None:
            raise RuntimeError("previous controller still running")
        with self.lock:
            if self.proc is p:
                self.proc, self.state, self.t_state = None, None, 0.0

    def switch(self, mode):
        try:
            self.stop()
            with self.lock:
                self.manual_restart = False
                self.mode, self.note, self.quick, self.t_exit = mode, "", 0, None
                with self.hub.lock:
                    self.hub.last = (0.0, 0.0, 0)
                self.start()
        except (OSError, RuntimeError) as exc:
            with self.lock:
                self.note = "切换失败 " + str(exc)
                if not self.running():
                    self.mode, self.manual_restart = DEFAULT, True
        finally:
            with self.lock:
                self.busy = ""
            self.push()

    def set_mode(self, mode, client=None, confirm=False):
        with self.lock:
            if client is not None and client is not self.hub.driver:
                return "只有控制端可以切换策略"
            if not isinstance(mode, str) or mode not in self.modes:
                return "未知策略"
            if self.busy or self.stopping:
                return "正在切换，请稍等"
            if mode == self.mode and self.running():
                return ""
            if self.running() and not self.idle():
                return "请等待机器人进入待机状态"
            if mode == FAST and not self.idle():
                return "先恢复常规策略并确认待机，再切换高速"
            if mode == FAST and not confirm:
                return "请确认高速模式风险"
            try:
                error = preflight(mode, self.modes[mode]["args"])
            except OSError as exc:
                return str(exc)
            if error:
                return error
            self.busy = "正在切换到 %s…" % self.modes[mode]["label"]
        self.push()
        threading.Thread(target=self.switch, args=(mode,), daemon=True).start()
        return ""

    def status(self):
        with self.lock:
            return dict(mode=self.mode, running=self.running(), pid=self.proc.pid if self.running() else None,
                        state=self.state if self.fresh() else None,
                        busy=self.busy, clients=len(self.hub.clients), note="" if self.fresh() else self.note)

    def stop_if_silent(self):
        """A stale RUN is never IDLE. Wait for actual process exit before recovery."""
        with self.lock:
            if self.stopping or self.busy or not self.running():
                return
            if time.monotonic() - max(self.t_start, self.t_state) < SILENT_S:
                return
            self.busy = "控制程序失联，正在停止…"
        self.push()
        try:
            self.stop()
            with self.lock:
                self.manual_restart = True
                self.note = "控制程序失联后已停止，请检查机器人并重新选择常规策略"
        except (OSError, RuntimeError) as exc:
            with self.lock:
                self.note = "停止失败 " + str(exc)
        finally:
            with self.lock:
                self.busy = ""
            self.push()

    def watch(self):
        last = None
        while not self.stopping:
            time.sleep(0.5)
            self.stop_if_silent()
            with self.lock:
                if not self.busy and self.proc is not None and self.proc.poll() is not None:
                    code, life = self.proc.returncode, time.monotonic() - self.t_start
                    self.proc, self.state, self.t_exit = None, None, time.monotonic()
                    self.quick = self.quick + 1 if life < 20.0 else 0
                    self.say("program ended (exit %s after %.0f s)" % (code, life))
                    if code == calib.EXIT_UNCALIBRATED:
                        self.mode, self.manual_restart = DEFAULT, True
                        self.note = calib.calibration_hint()
                        self.say(self.note)
                    elif self.mode == FAST:
                        self.mode = DEFAULT
                        self.note = "高速控制程序已退出，恢复常规 RL"
                    elif self.quick:
                        self.note = f"控制程序启动失败，自动重试。请检查 {self.run_log}"
                if (
                    not self.busy
                    and not self.manual_restart
                    and self.proc is None
                    and not self.stopping
                    and (
                        self.t_exit is None
                        or time.monotonic() - self.t_exit > (self.restart_s if self.quick < 5 else RESTART_SLOW_S)
                    )
                ):
                    self.start()
                now = (self.mode, self.busy, self.note, self.running())
            if now != last:
                last = now
                self.push()

    def control(self):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.bind(("127.0.0.1", self.ctl_port))
            while True:
                data, addr = s.recvfrom(4096)
                try:
                    m = json.loads(data)
                    if m.get("cmd") == "status":
                        out = self.status()
                    elif m.get("cmd") == "mode":
                        out = dict(error=self.set_mode(m.get("m"), confirm=m.get("confirm") is True))
                    else:
                        out = dict(error="unknown command")
                except (AttributeError, ValueError) as exc:
                    out = dict(error=str(exc))
                try:
                    s.sendto(json.dumps(out).encode(), addr)
                except OSError as exc:
                    self.say("management reply failed: %s" % exc)

    def stale(self):
        """A process left by an earlier front holds the motors' port: out with it."""
        try:
            pid = int(open(self.run_pid).read())
            if b"microchick.control.run" not in open("/proc/%d/cmdline" % pid, "rb").read():
                return
        except (OSError, ValueError):
            return
        self.say("stopping the program left running (pid %d)" % pid)
        for sig in (signal.SIGINT, signal.SIGTERM):
            try:
                os.kill(pid, sig)
            except OSError:
                return
            for _ in range(int(STOP_S * 5)):
                time.sleep(0.2)
                if not os.path.exists("/proc/%d" % pid):
                    return

    def up(self, rt=True):
        from http.server import ThreadingHTTPServer
        if rt:
            webpad.unrealtime()
        http, _, status = self.ports
        self.httpd = ThreadingHTTPServer(("0.0.0.0" if rt else "127.0.0.1", http), webpad.make_handler(self.hub))
        self.stale()
        threading.Thread(target=self.hub.status_loop, args=(status,), daemon=True).start()
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()
        threading.Thread(target=self.control, daemon=True).start()

    def serve(self):
        self.up()

        def leave(sig, frm):
            self.stopping = True
            self.stop()
            raise SystemExit(0)

        signal.signal(signal.SIGTERM, leave)
        signal.signal(signal.SIGINT, leave)
        self.say("http://%s:%d" % (webpad.lan_addresses()[0], self.ports[0]))
        with self.lock:
            self.start()
        self.watch()


def request(m, port=CTL_PORT, timeout=3.0):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.settimeout(timeout)
        s.sendto(json.dumps(m).encode(), ("127.0.0.1", port))
        try:
            return json.loads(s.recvfrom(65536)[0])
        except socket.timeout:
            return dict(error="no answer from the front (systemctl status chick-front)")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", nargs="?", choices=["serve", "mode", "status"], default="status")
    parser.add_argument("mode", nargs="?", choices=MODES)
    parser.add_argument("--confirm-fast", action="store_true", help="acknowledge the 4 m/s braking risk")
    args = parser.parse_args(argv)
    if args.command == "serve":
        return Front().serve()
    if args.command == "mode" and not args.mode:
        parser.error("missing mode")
    out = request(dict(cmd=args.command, m=args.mode, confirm=args.confirm_fast))
    if out.get("error"):
        sys.exit("refused: " + out["error"])
    print(json.dumps(out, ensure_ascii=False))


if __name__ == "__main__":
    main()
