"""src/microchick/teleop/webpad.html in a real browser: headless Chrome driven over its debugging port (no extra
packages), the real
web pad server, real key events. PC only: needs Chrome (CHROME=<binary>); NO_CHROME=1 skips it on purpose.
Checked (an e-stop pressed while START was held down did not end the hold, START went out 0.5 s later):
a START hold under way ends with the e-stop (key and button), with a window that loses the focus and with the driver's
seat; a plain hold still starts, also right after such an e-stop.   python tests/cases/test_webpad_page.py"""
import base64
import json
import os
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import urllib.request


from microchick.teleop import webpad as W

HTTP, CMD, STATUS, DBG = 18090, 47831, 47832, 9344
FAILS = []
KEYS = {"Enter": dict(key="Enter", code="Enter", windowsVirtualKeyCode=13),
        "Space": dict(key=" ", code="Space", windowsVirtualKeyCode=32),
        "ArrowUp": dict(key="ArrowUp", code="ArrowUp", windowsVirtualKeyCode=38)}


def ok(cond, what):
    print("  %-4s %s" % ("ok" if cond else "FAIL", what))
    if not cond:
        FAILS.append(what)


def find_chrome():
    c = os.environ.get("CHROME")
    if c:
        return c
    for n in ("google-chrome", "chromium", "chromium-browser"):
        if shutil.which(n):
            return shutil.which(n)
    mac = "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome"
    return mac if os.path.exists(mac) else None


class Cdp:
    """Chrome's debugging protocol over its WebSocket: call() sends one command and waits for its answer."""

    def __init__(self, ws_url):
        host, path = ws_url[len("ws://"):].split("/", 1)
        h, port = host.split(":")
        self.s = socket.create_connection((h, int(port)), timeout=15)
        key = base64.b64encode(os.urandom(16)).decode()
        self.s.sendall(("GET /%s HTTP/1.1\r\nHost: %s\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                        "Sec-WebSocket-Key: %s\r\nSec-WebSocket-Version: 13\r\n\r\n" % (path, host, key)).encode())
        head = b""
        while b"\r\n\r\n" not in head:
            head += self.s.recv(1)
        assert b"101" in head.split(b"\r\n")[0], head
        self.rf, self.n = self.s.makefile("rb"), 0

    def call(self, method, **params):
        self.n += 1
        payload = json.dumps({"id": self.n, "method": method, "params": params}).encode()
        mask, n = os.urandom(4), len(payload)
        body = bytes(b ^ mask[i & 3] for i, b in enumerate(payload))
        head = bytes([0x81, 0x80 | n]) if n < 126 else bytes([0x81, 0x80 | 126]) + struct.pack(">H", n)
        self.s.sendall(head + mask + body)
        while True:
            f = W.ws_read(self.rf, max_bytes=8 * 1024 * 1024)
            assert f is not None, "Chrome closed the debugging connection"
            if f[0] != 1:
                continue
            m = json.loads(f[1])
            if m.get("id") == self.n:
                assert "error" not in m, m
                return m.get("result", {})

    def ev(self, expr):
        r = self.call("Runtime.evaluate", expression=expr, returnByValue=True)
        assert "exceptionDetails" not in r, r
        return r["result"].get("value")

    def key(self, kind, name):
        self.call("Input.dispatchKeyEvent", type=kind, **KEYS[name])


def main():
    if os.environ.get("NO_CHROME") == "1":
        print("WEBPAD PAGE SKIPPED on request (NO_CHROME=1): the page's key handling was not tested")
        return
    chrome = find_chrome()
    if not chrome:
        sys.exit("WEBPAD PAGE: no Chrome found (CHROME=<binary>, or NO_CHROME=1 to skip this test on purpose)")
    pad = W.WebPad(spawn=True, http_port=HTTP, cmd_port=CMD, status_port=STATUS)
    events, stop = [], threading.Event()

    def feed():                                    # what the control loop does: read the pad, report IDLE
        while not stop.is_set():
            pad.poll()
            for k in pad.take_presses():
                events.append((time.monotonic(), k))
            pad.report(state="IDLE", tilt=1.0, cmd=[0.0, 0.0, 0.1325], trot=[30, 30, 30, 30], late=0)
            time.sleep(0.02)
    threading.Thread(target=feed, daemon=True).start()
    prof = tempfile.mkdtemp(prefix="chick-pad-chrome-")
    proc = subprocess.Popen([chrome, "--headless=new", "--remote-debugging-port=%d" % DBG, "--user-data-dir=" + prof,
                             "--no-first-run", "--disable-gpu", "http://127.0.0.1:%d/" % HTTP],
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        url = None
        for _ in range(100):
            time.sleep(0.2)
            try:
                for t in json.load(urllib.request.urlopen("http://127.0.0.1:%d/json" % DBG, timeout=2)):
                    if t.get("type") == "page" and ":%d" % HTTP in t.get("url", ""):
                        url = t["webSocketDebuggerUrl"]
            except OSError:
                pass
            if url:
                break
        assert url, "Chrome did not open the page"
        cdp = Cdp(url)
        cdp.call("Emulation.setFocusEmulationEnabled", enabled=True)
        # CDP can expose a page before its inline script has run. Wait for a
        # live status frame before reading controls or requesting the seat.
        connected = ('document.readyState !== "loading" && typeof S !== "undefined"'
                     ' && S.open && S.state === "IDLE" && alive()')
        ready = connected + ' && S.role === "driver" && !document.getElementById("start").classList.contains("dis")'
        deadline = time.monotonic() + 15
        requested = False
        while time.monotonic() < deadline:
            if cdp.ev(ready):
                break
            if not requested and cdp.ev(connected + ' && S.role === "viewer"'):
                cdp.ev('document.getElementById("take").dispatchEvent(new PointerEvent("pointerdown", {bubbles:true}))')
                requested = True
            time.sleep(0.25)
        else:
            raise AssertionError("timed out waiting for an IDLE driver with START enabled")

        def case(what, during, start_wanted, estop_wanted=False, after=None):
            """Enter down, `during` 0.1 s later, Enter still down until 0.9 s (the hold fires at 0.5 s)."""
            t0 = time.monotonic()
            cdp.key("keyDown", "Enter")
            time.sleep(0.1)
            if during:
                during()
            time.sleep(0.8)
            cdp.key("keyUp", "Enter")
            time.sleep(0.25)
            got = [k for t, k in events if t >= t0]
            ok(
                (W.KEY_START in got) == start_wanted and (not estop_wanted or W.KEY_ESTOP in got),
                "%s: %s (keys that reached the loop: %s)"
                % (what, "START goes out" if start_wanted else "no START", got),
            )
            if after:
                after()
                time.sleep(0.3)

        def tap():
            t0 = time.monotonic()
            cdp.key("keyDown", "Enter")
            time.sleep(0.2)
            cdp.key("keyUp", "Enter")
            time.sleep(0.7)
            ok(W.KEY_START not in [k for t, k in events if t >= t0], "a short tap on START: no START")

        def space():
            cdp.key("keyDown", "Space")
            cdp.key("keyUp", "Space")
        role = lambda r: cdp.ev('S.ws.onmessage({data: JSON.stringify({t:"role", role:"%s", taken:true})})' % r)   # noqa: E731
        case("START held 0.9 s", None, True)
        tap()
        case("START held, e-stop key 0.1 s later", space, False, estop_wanted=True)
        case(
            "START held, e-stop button 0.1 s later",
            lambda: cdp.ev(
                'document.getElementById("estop").dispatchEvent(new PointerEvent("pointerdown", {bubbles:true}))'
            ),
            False,
            estop_wanted=True,
        )
        case(
            "START held, the window loses the focus 0.1 s later",
            lambda: cdp.ev('window.dispatchEvent(new Event("blur"))'),
            False,
        )
        case(
            "START held, the driver's seat goes 0.1 s later",
            lambda: role("viewer"),
            False,
            after=lambda: role("driver"),
        )
        ok(cdp.ev(ready), "driver again, START live")
        case("START held 0.9 s after all that", None, True)

        # direction-key view : a switch in the page, four buttons (前 后 左 右), same vx / wz / deadman as the stick
        def ptr(sel, kind, pid):
            cdp.ev(
                'document.querySelector(%s).dispatchEvent(new PointerEvent(%s, {bubbles:true, pointerId:%d, '
                'isPrimary:true}))'
                % (json.dumps(sel), json.dumps(kind), pid)
            )

        def axes(wait=0.25):
            time.sleep(wait)
            pad.poll()
            return (round(pad.axis(W.AX_VX), 3), round(pad.axis(W.AX_WZ), 3), pad.keys.get(W.KEY_DEADMAN, 0))

        ok(
            cdp.ev('S.view') == "stick"
            and cdp.ev('getComputedStyle(document.getElementById("dpad")).display') == "none",
            "the stick is the view by default; the direction keys are hidden",
        )
        cdp.ev(
            'document.querySelector("#viewsw [data-v=dpad]").dispatchEvent(new PointerEvent("pointerdown", '
            '{bubbles:true}))'
        )
        time.sleep(0.1)
        ok(cdp.ev('S.view') == "dpad" and cdp.ev('getComputedStyle(document.getElementById("dpad")).display') != "none"
           and cdp.ev('getComputedStyle(document.getElementById("stick")).display') == "none"
           and cdp.ev('localStorage.getItem("chickpad.view")') == "dpad",
           "the switch shows the direction keys, hides the stick and remembers the view")
        # hiding the stick once hid the gBody gradient the chick is painted with (it sat in the knob's svg),
        # so the chick lost its yellow body in the direction-key view
        vis = (
            '(() => { const g = document.getElementById("gBody"); if (!g || g.closest("#stick, #dpad")) return false;'
            ' for (let e = g.closest("svg"); e; e = e.parentElement) if (getComputedStyle(e).display === "none") '
            'return false;'
            ' return true; })()'
        )
        ok(cdp.ev(vis), "the chick's own colours (gBody gradient) stay shown while the stick is hidden")
        ptr(".dbtn.up", "pointerdown", 11)
        a = axes()
        ok(a == (1.0, 0.0, 1), "holding up: vx +1 (full speed straight), no turn, deadman on %s" % (a,))
        s = cdp.ev('document.querySelector(".dbtn.up").classList.contains("on")')
        ok(bool(s), "the held button is lit")
        ptr(".dbtn.left", "pointerdown", 12)
        a = axes()
        ok(a == (1.0, 1.0, 1), "up + left together: full forward and left turn %s" % (a,))
        ptr(".dbtn.up", "pointerup", 11)
        ptr(".dbtn.left", "pointerup", 12)
        a = axes()
        ok(a == (0.0, 0.0, 0), "both let go: zero, deadman off %s" % (a,))
        ptr(".dbtn.right", "pointerdown", 13)
        a = axes()
        ok(a == (0.0, -1.0, 1), "holding right: turn right (wz -1, as the stick to the right) %s" % (a,))
        cdp.ev('window.dispatchEvent(new Event("blur"))')
        a = axes()
        ok(a == (0.0, 0.0, 0), "a lost focus lets go of a held direction button %s" % (a,))
        ptr(".dbtn.down", "pointerdown", 14)
        a = axes()
        ok(a == (-1.0, 0.0, 1), "holding down: vx -1 (backward) %s" % (a,))
        ptr(".dbtn.down", "pointerup", 14)
        time.sleep(0.1)
        cdp.key("keyDown", "ArrowUp")
        a = axes()
        ok(a == (1.0, 0.0, 1), "the arrow keys drive in the direction-key view too %s" % (a,))
        cdp.key("keyUp", "ArrowUp")
        a = axes()
        ok(a == (0.0, 0.0, 0), "arrow key let go: zero %s" % (a,))
        ptr(".dbtn.up", "pointerdown", 15)
        time.sleep(0.2)
        cdp.ev(
            'document.querySelector("#viewsw [data-v=stick]").dispatchEvent(new PointerEvent("pointerdown", '
            '{bubbles:true}))'
        )
        a = axes()
        ok(
            a == (0.0, 0.0, 0)
            and cdp.ev('S.view') == "stick"
            and cdp.ev('localStorage.getItem("chickpad.view")') == "stick"
            and cdp.ev('getComputedStyle(document.getElementById("stick")).display') != "none"
            and cdp.ev(vis),
            "switching back to the stick lets go of a held button and shows the stick again %s" % (a,),
        )
        cdp.ev('localStorage.removeItem("chickpad.view")')

        # Stand in for the front's status messages and capture only mode requests.
        cdp.ev('''window.sentModes = [];
          const realSend = send;
          send = m => m.t === "mode" ? sentModes.push(m) : realSend(m);
          window.reportMode = mode => S.ws.onmessage({data:JSON.stringify(
            {t:"front",mode,busy:"",note:"",running:true,hips:mode!=="bc"})});
          window.pickRL = value => {
            $("rlWeights").value = value;
            $("rlWeights").dispatchEvent(new Event("change"));
          };
          reportMode("ppo")''')
        time.sleep(0.25)
        ok(cdp.ev('canSwitch() && !$("rlWeights").disabled'), "driver in IDLE can pick RL weights")
        cdp.call("Emulation.setDeviceMetricsOverride", width=390, height=844, deviceScaleFactor=2, mobile=True)
        cdp.ev('pickRL("v13p4")')
        ok(cdp.ev('!$("fastConfirm").hidden && !sentModes.length'), "high speed requires explicit confirmation")
        ok(cdp.ev('''$("msgtxt").textContent === "4 m/s 松杆可能失稳。\\n仅限封闭空旷场地。"'''),
           "high speed confirmation explains braking risk and operating conditions")
        ok(cdp.ev('$("modes").classList.contains("dis") && document.querySelector("[data-m=bc]").disabled'),
           "other strategies dimmed during high speed confirmation")
        if os.environ.get("MICROCHICK_SCREENSHOT"):
            with open(os.environ["MICROCHICK_SCREENSHOT"], "wb") as output:
                output.write(base64.b64decode(cdp.call("Page.captureScreenshot", format="png")["data"]))
        cdp.ev('$("fastNo").click()')
        ok(cdp.ev('$("fastConfirm").hidden && !sentModes.length'), "cancel retains v9a")
        cdp.ev('pickRL("v13p4"); $("fastYes").click()')
        ok(
            cdp.ev("sentModes") == [dict(t="mode", m="v13p4", confirm=True)],
            "confirm selects the high speed preset once",
        )
        cdp.ev('reportMode("v13p4")')
        time.sleep(0.2)
        ok(cdp.ev('$("rlLabel").textContent.includes("4 m/s")'), "acknowledgement shows the active speed")
        cdp.ev('document.querySelector("[data-m=bc]").click()')
        ok(cdp.ev('sentModes.at(-1).m') == "bc", "switch back to imitation learning on the same page")
        ok(cdp.ev("""(() => {
            S.ws.onmessage({data:JSON.stringify({t:"s",state:"RUN",jk:0})});
            const blocked = !jumpReady() && $("start").classList.contains("dis");
            $("modes").dispatchEvent(new PointerEvent("pointerdown", {bubbles:true}));
            return blocked && $("msgtxt").textContent.includes("待机");
        })()"""), "stale jump data is ignored and mode lock is explained while running")
        ok(cdp.ev("""(() => {
            S.ws.onmessage({data:JSON.stringify({t:"front",mode:"ppo",running:false,busy:"",hips:true})});
            document.querySelector("[data-m=lqr]").click();
            return sentModes.at(-1).m === "lqr" && $("rlWeights").querySelector('[value="v13p4"]').disabled;
        })()"""), "the driver can recover to LQR but cannot start high speed without a controller")
        role("viewer")
        ok(cdp.ev('$("rlWeights").disabled'), "viewer cannot switch RL weights")
    finally:
        stop.set()
        proc.terminate()
        try:
            proc.wait(5)
        except subprocess.TimeoutExpired:
            proc.kill()
        pad.close()
        shutil.rmtree(prof, ignore_errors=True)
    if FAILS:
        print("WEBPAD PAGE FAILED: %d" % len(FAILS))
        for f in FAILS:
            print("  -", f)
        sys.exit(1)
    print(
        "WEBPAD PAGE OK: in Chrome, a START hold ends with the e-stop (key, button), a lost focus and a lost seat; "
        "a plain hold starts"
    )


if __name__ == "__main__":
    main()
