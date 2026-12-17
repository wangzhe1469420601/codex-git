import json
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from uuid import uuid4

from .control import DT
from .motion_api import TeachingStore, parse_natural_language
from .serial_backend import HTTP_JOG_GRACE


class SingleInstanceLock:
    """Process-wide lock that prevents two serial control services."""
    def __init__(self, port=8766):
        self.port = port
        self.socket = None

    def acquire(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 0)
        try:
            sock.bind(("127.0.0.1", self.port))
            sock.listen(1)
        except OSError as exc:
            sock.close()
            raise RuntimeError("control_service_already_running") from exc
        self.socket = sock
        return self

    def close(self):
        if self.socket is not None:
            self.socket.close()
            self.socket = None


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
        if (self.path not in ("/cmd", "/command") or self.headers.get("Host") != host or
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
            if self.path == "/command":
                result = self.server.dispatch_natural(req)
            else:
                result = self.server.dispatch(req)
            data = dict(ok=True, id=req.get("id", uuid4().hex), **result)
        except (KeyError, TypeError, ValueError, OverflowError, RecursionError,
                RuntimeError, OSError) as e:
            data = dict(ok=False, error=str(e))
        self.reply(json.dumps(data, allow_nan=False).encode(), "application/json")


class ControlServer(ThreadingHTTPServer):
    def __init__(self, port, controller):
        super().__init__(("127.0.0.1",port), Handler)
        self.controller = controller
        self.teaching = TeachingStore(Path("local") / "teaching.jsonl")
        self.manual = bool(getattr(controller, "manual_control", False))
        self.lock = threading.Lock()
        self.epoch = uuid4().hex
        self.expires = None

    def dispatch(self, req):
        cmd = req.get("cmd")
        if cmd == "command":
            return self.dispatch_natural(req)
        if cmd == "teach_record":
            with self.lock:
                state = self.controller.command({"cmd": "status"})["state"]
                item = self.teaching.append(req.get("stage", "S"), state,
                                            label=req.get("label"),
                                            source_text=req.get("source_text"))
                return {"event": "recorded", "item": item}
        if cmd == "teach_list":
            return {"records": self.teaching.load()}
        if cmd == "teach_export":
            records = self.teaching.load()
            payload = "".join(json.dumps(item, ensure_ascii=False, allow_nan=False) + "\n"
                               for item in records)
            return {"records": records, "jsonl": payload}
        with self.lock:
            self.expire()
            if self.manual and cmd == "release" and req.get("epoch") != self.epoch:
                raise ValueError("stale_control")
            if self.manual and cmd not in ("status", "status_fast", "stop", "release"):
                if req.get("epoch") != self.epoch:
                    raise ValueError("stale_control")
            elif (not self.manual and cmd not in ("status", "result", "stop")
                  and req.get("epoch") != self.epoch):
                raise ValueError("stale_control")
            result = self.controller.command(req)
            if cmd in ("stop", "release"):
                self.epoch = uuid4().hex
                self.expires = None
            if cmd in ("jog","tcp"):
                self.expires = time.monotonic() + HTTP_JOG_GRACE
            # Every response that carries a state must include the current
            # control epoch. ManualController deliberately keeps the epoch out
            # of its hardware state cache, so adding it only to status replies
            # made the first Jog response overwrite the browser's epoch with
            # None. The next hold-repeat request was then rejected as
            # ``stale_control`` and continuous buttons stopped after one tick.
            if isinstance(result.get("state"), dict):
                result["state"]["epoch"] = self.epoch
            return result

    def dispatch_natural(self, req):
        text = req.get("text") or req.get("command")
        parsed = parse_natural_language(text)
        result = None
        for action in parsed["actions"]:
            kind = action["type"]
            if kind == "stop":
                command = "stop"
            elif kind == "gripper":
                command = "grip"
                state = self.controller.command({"cmd": "status"})["state"]
                current = int(state["ticks"][-1])
                action = {"tick": 3150 if action["mode"] == "close" else 2047}
            elif kind == "joint_relative":
                state = self.controller.command({"cmd": "status"})["state"]
                q = list(state["q"])
                q[{"base": 0, "shoulder": 1, "elbow": 2, "wrist": 3}[action["joint"]]] += action["delta_deg"]
                command, action = "joint_move", {"q": q}
            elif kind == "cartesian_absolute":
                command, action = "cartesian_move", {"target_mm": action["target_mm"], "pitch_deg": action["pitch_deg"]}
            elif kind == "cartesian_relative":
                state = self.controller.command({"cmd": "status"})["state"]
                target = [a + b for a, b in zip(state["pose"][:3], action["delta_mm"])]
                command, action = "cartesian_move", {"target_mm": target, "pitch_deg": action["pitch_deg"]}
            elif kind == "teach_point":
                records = [r for r in self.teaching.load() if r.get("stage") == action["stage"]]
                if not records:
                    raise ValueError("teach_point_not_found")
                point = records[-1]
                command, action = "cartesian_move", {
                    "target_mm": point["position_b_mm"],
                    "pitch_deg": point.get("pitch_deg", 0.0),
                }
            else:
                raise ValueError("unsupported_action")
            result = self.dispatch({"cmd": command, "owner": req.get("owner"),
                                    "id": req.get("id", uuid4().hex),
                                    "epoch": req.get("epoch"), **action})
        return {"parsed": parsed, **(result or {})}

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
            # The serial worker renews the firmware lease independently of
            # HTTP response latency. Keep the HTTP expiry aligned with the
            # latest Jog request while the controller still has one active.
            if getattr(self.controller, "_jog_vector", None) is not None:
                self.expires = time.monotonic() + HTTP_JOG_GRACE
            elif self.manual:
                self.expires = None


def serve(port=8765, observe=None, manual=None, unified=False,
          confirm=False, workspace_clear=False, physical_stop_ready=False,
          full_range=False):
    if sum(bool(x) for x in (observe, manual)) != 1:
        raise ValueError("invalid_backend")
    singleton = SingleInstanceLock().acquire()
    controller = None
    try:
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
        else:
            raise ValueError("invalid_backend")
    except Exception:
        singleton.close()
        raise
    try:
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
            controller.close()
    finally:
        singleton.close()


if __name__ == "__main__":
    serve()

