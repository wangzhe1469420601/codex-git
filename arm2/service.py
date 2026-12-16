import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from uuid import uuid4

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
            result = self.server.dispatch(req)
            data = dict(ok=True, id=req["id"], **result)
        except (KeyError, TypeError, ValueError, OverflowError, RecursionError) as e:
            data = dict(ok=False, error=str(e))
        self.reply(json.dumps(data, allow_nan=False).encode(), "application/json")


class ControlServer(ThreadingHTTPServer):
    def __init__(self, port, controller):
        super().__init__(("127.0.0.1",port), Handler)
        self.controller = controller
        self.manual = bool(getattr(controller, "manual_control", False))
        self.lock = threading.Lock()
        self.epoch = uuid4().hex
        self.expires = None

    def dispatch(self, req):
        cmd = req.get("cmd")
        with self.lock:
            self.expire()
            if cmd == "stop":
                self.epoch = uuid4().hex
                self.expires = None
            elif (not self.manual and cmd not in ("status","result")
                  and req.get("epoch") != self.epoch):
                raise ValueError("stale_control")
            result = self.controller.command(req)
            if cmd in ("jog","tcp"):
                self.expires = time.monotonic() + .15
            if cmd == "status":
                result["state"]["epoch"] = self.epoch
            return result

    def expire(self):
        if self.expires and time.monotonic() >= self.expires:
            self.expires = None
            self.epoch = uuid4().hex
            expire = getattr(self.controller, "expire", None)
            if expire:
                expire()
            else:
                self.controller.step()

    def tick(self):
        with self.lock:
            self.controller.step()
            if self.expires and self.controller.state()["mode"] not in ("jog","tcp"):
                self.epoch = uuid4().hex
                self.expires = None


def serve(port=8765, native=False, observe=None, manual=None, unified=False,
          confirm=False, workspace_clear=False, physical_stop_ready=False,
          full_range=False):
    if sum(bool(x) for x in (native, observe, manual)) > 1:
        raise ValueError("invalid_backend")
    if unified and not (observe or manual):
        raise ValueError("invalid_backend")
    if manual:
        from .serial_backend import ManualController, SerialLink, UNIFIED
        controller = ManualController(
            SerialLink(manual, UNIFIED), confirm=confirm,
            workspace_clear=workspace_clear,
            physical_stop_ready=physical_stop_ready,
            full_range=full_range,
        )
    elif observe:
        from .serial_backend import Observer, SerialLink, DEV53, UNIFIED
        controller = Observer(SerialLink(observe,UNIFIED if unified else DEV53))
    elif native:
        from .native import NativeController
        controller = NativeController()
    else:
        controller = Simulator()
    with ControlServer(port, controller) as server:
        done = threading.Event()
        def update():
            deadline = time.perf_counter()
            while not done.is_set():
                server.tick()
                deadline = max(deadline+DT,time.perf_counter())
                time.sleep(max(.001, deadline-time.perf_counter()))
        worker = threading.Thread(target=update,daemon=True)
        worker.start()
        try:
            server.serve_forever()
        finally:
            done.set()
            worker.join()
            if native or observe or manual:
                controller.close()


if __name__ == "__main__":
    serve()

