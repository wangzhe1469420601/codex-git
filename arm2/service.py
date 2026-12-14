import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from .control import DT, Simulator


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    disable_nagle_algorithm = True
    def log_message(self, *args):
        pass

    def reply(self, content, mime):
        self.send_response(200)
        self.send_header("Content-Type", mime)
        self.send_header("Content-Length", str(len(content)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Frame-Options", "DENY")
        self.end_headers()
        self.wfile.write(content)

    def do_GET(self):
        if self.path != "/":
            return self.send_error(404)
        self.reply(Path(__file__).with_name("index.html").read_bytes(), "text/html; charset=utf-8")

    def do_POST(self):
        host = "127.0.0.1:" + str(self.server.server_port)
        if (self.path != "/cmd" or self.headers.get("Host") != host or
                self.headers.get("Origin", "http://"+host) != "http://"+host or
                self.headers.get_content_type() != "application/json"):
            return self.send_error(403)
        try:
            length = int(self.headers.get("Content-Length",0))
            if not 0 < length <= 4096:
                return self.send_error(413)
            req = json.loads(self.rfile.read(length))
            if not isinstance(req, dict):
                raise ValueError("object_required")
            with self.server.lock:
                result = self.server.controller.command(req)
            data = dict(ok=True, id=req["id"], **result)
        except (KeyError, TypeError, ValueError, OverflowError, RecursionError) as e:
            data = dict(ok=False, error=str(e))
        self.reply(json.dumps(data, allow_nan=False).encode(), "application/json")


def serve(port=8765):
    with ThreadingHTTPServer(("127.0.0.1",port),Handler) as server:
        server.controller = Simulator()
        server.lock = threading.Lock()
        def update():
            deadline = time.perf_counter()
            while True:
                with server.lock:
                    server.controller.step()
                deadline = max(deadline+DT,time.perf_counter())
                time.sleep(max(.001, deadline-time.perf_counter()))
        threading.Thread(target=update,daemon=True).start()
        server.serve_forever()


if __name__ == "__main__":
    serve()

