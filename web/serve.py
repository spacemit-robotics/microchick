"""Serve web/ on http://127.0.0.1:8765 (or the next free port) and open it in the default browser. Ctrl+C stops.
If the sim server is already running, only the page is opened."""
import functools
import http.server
import os
import sys
import urllib.request
import webbrowser

HERE = os.path.dirname(os.path.abspath(__file__))
PORT = int(os.environ.get("PORT", "8765"))      # first port tried; ports used by other programs are skipped


class Handler(http.server.SimpleHTTPRequestHandler):
    extensions_map = {**http.server.SimpleHTTPRequestHandler.extensions_map,
                      ".wasm": "application/wasm", ".js": "text/javascript", ".mjs": "text/javascript",
                      ".json": "application/json", ".xml": "text/xml", ".stl": "application/octet-stream"}

    def end_headers(self):
        self.send_header("Cache-Control", "no-cache")
        super().end_headers()

    def do_GET(self):
        if self.path == "/__chick":
            self.send_response(200)
            self.end_headers()
            self.wfile.write(b"chick")
            return
        super().do_GET()

    def log_message(self, *a):
        pass


class Server(http.server.ThreadingHTTPServer):
    request_queue_size = 128          # the default backlog of 5 drops parallel asset requests on macOS
    daemon_threads = True


def url(port):
    return "http://127.0.0.1:%d/" % port


def ours(port):
    try:
        return urllib.request.urlopen(url(port) + "__chick", timeout=0.5).read() == b"chick"
    except Exception:
        return False


def main():
    handler = functools.partial(Handler, directory=HERE)
    srv = None
    for port in range(PORT, PORT + 20):
        if ours(port):
            print("already running:", url(port))
            if "--no-open" not in sys.argv:
                webbrowser.open(url(port))
            return
        try:
            srv = Server(("127.0.0.1", port), handler)
            break
        except OSError:
            continue                  # taken by another program
    if srv is None:
        sys.exit("no free port in %d-%d" % (PORT, PORT + 19))
    print("小鸡仿真: %s  (Ctrl+C 退出)" % url(port), flush=True)
    if "--no-open" not in sys.argv:
        webbrowser.open(url(port))
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
