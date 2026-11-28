"""Isolated HTTP contract double: standard library only, no device imports."""
import argparse
import json
import secrets
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit

STATIC = Path(__file__).resolve().parents[1] / "static"


class Fixture:
    def __init__(self):
        self.lock = threading.RLock()
        self.token = secrets.token_hex(16)
        self.reset({})

    def reset(self, options):
        with self.lock:
            self.options = dict(options)
            self.session = secrets.token_hex(16)
            self.events = []
            self.press = None
            self.reason = ""
            self.fault = False
            self.connected = True
            self.started = time.monotonic()

    def record(self, action, **extra):
        # Never retain a request body or identity in evidence.
        self.events.append(dict(action=action, time_ms=round((time.monotonic() - self.started) * 1000), **extra))

    def update(self):
        p = self.press
        now = time.monotonic()
        if not p:
            return
        if not p["stopping"] and now - p["renewed"] > .350:
            self.record("lease_expired")
            self.reason = "lease_expired"
            p.update(stopping=True, stop_at=now)
        if p["stopping"] and now >= p["stop_at"]:
            self.record("stopped")
            self.press = None
        elif not p["stopping"] and not p["active"] and now >= p["activate_at"]:
            p["active"] = True
            self.record("motion_started", axis=p["axis"], direction=p["direction"])

    def status(self):
        with self.lock:
            self.update()
            p = self.press
            supported = self.options.get("supported", True)
            return dict(version="1.0.5-fixture", jobs=[], closing=False,
                        camera=dict(running=False, age_ms=None, mode="live", calibrated=False, message="Offline test fixture"),
                        control=dict(mode="simulation", session_id=self.session if self.connected else None,
                                     owner="manual", connected=self.connected, busy=bool(p),
                                     state="fault" if self.fault else "ready", control_issue=None,
                                     torque_enabled=True, torque_verified=True,
                                     motion_ready=self.connected and not p and not self.fault,
                                     continuous_supported=supported,
                                     continuous=dict(active=bool(p and p["active"]), stopping=bool(p and p["stopping"]),
                                                     axis=p["axis"] if p else None,
                                                     direction=p["direction"] if p else 0, reason=self.reason),
                                     firmware="roarm-servo-console-0.3.5" if supported else "roarm-servo-console-0.3.4",
                                     axes=[dict(key=k, angle_deg=0, ticks=2048) for k in ("base", "shoulder", "elbow", "wrist", "gripper")],
                                     position_mm=[250, 0, 250], arm_points_mm=[], geometry_verified=False,
                                     message="Offline fixture; no hardware access", execution={}))

    def control(self, data):
        with self.lock:
            self.update()
            action = data.get("action")
            self.record(action, **({"axis": data.get("axis"), "direction": data.get("direction")}
                                  if action == "jog_start" else {}))
            if action.startswith("jog") and data.get("session_id") != self.session:
                raise ValueError("Session rejected")
            if action == "jog_start":
                if self.options.get("start_rejected"):
                    return {"accepted": False}, 0
                if not self.options.get("supported", True) or self.press or self.fault:
                    raise ValueError("Start rejected")
                now = time.monotonic()
                self.reason = ""
                self.press = dict(identity=data["press_id"], axis=data["axis"], direction=data["direction"],
                                  renewed=now, active=False, stopping=False,
                                  activate_at=now + self.options.get("activation_ms", 0) / 1000)
                self.update()
            elif action == "jog_keepalive":
                if self.options.get("keepalive_failure"):
                    raise ValueError("Lease rejected")
                if not self.press or self.press["stopping"] or self.press["identity"] != data["press_id"]:
                    raise ValueError("Inactive press")
                self.press["renewed"] = time.monotonic()
            elif action in ("jog_stop", "stop", "end"):
                if self.options.get("stop_failure") and action == "jog_stop":
                    raise ValueError("Stop acknowledgement unavailable")
                if self.press and (action != "jog_stop" or self.press["identity"] == data["press_id"]):
                    self.press.update(stopping=True, stop_at=time.monotonic() + self.options.get("stop_ms", 0) / 1000)
                    self.reason = "released"
                if action == "end":
                    self.connected = False
                self.update()
            elif action == "begin":
                self.connected = True
            elif action not in ("jog", "refresh", "plan", "diagnose"):
                raise ValueError("Unexpected control action")
            delay_key = {"jog_start": "start_ack_ms", "jog_keepalive": "keepalive_ack_ms", "jog_stop": "stop_ack_ms"}.get(action)
            return {"accepted": True}, self.options.get(delay_key, 0) / 1000


def handler_for(fixture):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def reply(self, value, status=200):
            body = json.dumps(value).encode()
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                pass

        def do_GET(self):
            path = urlsplit(self.path).path
            if path == "/api/bootstrap":
                return self.reply(dict(ok=True, result=dict(token=fixture.token, status=fixture.status())))
            if path == "/api/status":
                status = fixture.status()
                delay = fixture.options.get("status_delay_ms", 0) / 1000
                if delay:
                    with fixture.lock:
                        fixture.record("status_snapshot")
                    time.sleep(delay)
                return self.reply(dict(ok=True, result=status))
            if path == "/fixture/events":
                with fixture.lock:
                    fixture.update()
                    return self.reply(dict(events=fixture.events, active=bool(fixture.press), fake_hardware=True))
            name = "index.html" if path == "/" else path.lstrip("/")
            target = STATIC / name
            if target.parent != STATIC or not target.is_file():
                return self.reply(dict(ok=False, error="Not found"), 404)
            content = target.read_bytes()
            self.send_response(200)
            self.send_header("Content-Type", {".js": "text/javascript", ".css": "text/css", ".html": "text/html"}.get(target.suffix, "text/plain"))
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(content)))
            self.end_headers()
            self.wfile.write(content)

        def do_POST(self):
            try:
                data = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))) or b"{}")
                if self.path == "/fixture/config":
                    fixture.reset(data)
                    return self.reply(dict(ok=True))
                if self.path == "/fixture/terminal":
                    with fixture.lock:
                        fixture.reason = data["reason"]
                        fixture.fault = data.get("fault", False)
                        fixture.press = None
                        fixture.record("terminal", reason=fixture.reason)
                    return self.reply(dict(ok=True))
                if self.path == "/fixture/capability":
                    with fixture.lock:
                        fixture.options["supported"] = data["supported"]
                    return self.reply(dict(ok=True))
                if self.path != "/api/control" or self.headers.get("X-Arm-Token") != fixture.token:
                    return self.reply(dict(ok=False, error="Rejected"), 403)
                result, delay = fixture.control(data)
                if delay:
                    time.sleep(delay)
                self.reply(dict(ok=True, result=result))
            except (ValueError, KeyError):
                self.reply(dict(ok=False, error="Fixture operation rejected"), 409)
    return Handler


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=0)
    args = parser.parse_args()
    if args.port == 8766:
        parser.error("The real service port is forbidden")
    server = ThreadingHTTPServer(("127.0.0.1", args.port), handler_for(Fixture()))
    print(json.dumps(dict(port=server.server_port, fake_hardware=True)), flush=True)
    try:
        server.serve_forever()
    finally:
        server.server_close()
