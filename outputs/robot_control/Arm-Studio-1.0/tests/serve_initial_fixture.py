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
AXES = ("base", "shoulder", "elbow", "wrist", "gripper")
IDS = (11, 12, 13, 14, 15, 1)
CONVENTION = "roarm-existing-gripper-a-factory-v1"
LIMITS = dict(base=[-179.912109375, 180], shoulder=[-90, 88.9453125],
              elbow=[0, 179.912109375], wrist=[61.5234375, 298.4765625],
              gripper=[89.912109375, 186.85546875])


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
            self.fault = options.get("fault", False)
            self.connected = options.get("connected", True)
            self.started = time.monotonic()
            self.mode = options.get("mode", "simulation")
            self.positions = list(options.get("positions", [2044, 2385, 1699, 2255, 2496, 3020]))
            self.wide = options.get("wide", False)
            self.saved = dict(options.get("saved", {}))
            self.jobs = {}

    def angles(self):
        p = self.positions
        return dict(zip(AXES, [(2048-p[0])*360/4096, (p[1]-2048)*360/4096,
                               p[3]*360/4096-90, p[4]*360/4096,
                               (p[5]-1024)*360/4096]))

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
            status = dict(version="1.0.8-fixture", jobs=[], closing=False,
                        camera=dict(running=False, age_ms=None, mode="live", calibrated=False, message="Offline test fixture"),
                        control=dict(mode=self.mode, session_id=self.session if self.connected else None,
                                     owner="manual", connected=self.connected, busy=bool(p),
                                     state="fault" if self.fault else "ready", control_issue=self.options.get("control_issue"),
                                     torque_enabled=True, torque_verified=True,
                                     motion_ready=self.connected and not p and not self.fault and not self.options.get("outside_narrow", False),
                                     narrow_motion_available=not self.options.get("outside_narrow", False),
                                     continuous_supported=supported,
                                     capabilities_known=self.options.get("capabilities_known", True),
                                     motion_warning=self.options.get("motion_warning"),
                                     continuous=dict(active=bool(p and p["active"]), stopping=bool(p and p["stopping"]),
                                                     axis=p["axis"] if p else None,
                                                     direction=p["direction"] if p else 0, reason=self.reason),
                                     firmware=self.options.get("firmware", "roarm-servo-console-0.3.5" if supported else "roarm-servo-console-0.3.4"),
                                     axes=[dict(key=k, angle_deg=self.angles()[k], ticks=self.positions[i]) for k,i in zip(AXES,(0,1,3,4,5))],
                                     position_mm=[250, 0, 250], arm_points_mm=[], geometry_verified=False,
                                     message="Offline fixture; no hardware access", execution={}))
            if not self.options.get("legacy_backend"):
                status["control"].update(
                    manual_range=dict(supported=self.options.get("wide_supported", True), enabled=self.wide,
                                      firmware_enabled=self.wide or self.options.get("orphan", False),
                                      requires_confirmation=not self.wide,
                                      profile="roarm-gripper-a-factory-v1", limits_deg=LIMITS),
                    initial_position=self.saved.get(self.mode), initial_target=dict(shoulder=90, elbow=90),
                    initial_position_message=self.options.get("load_error", ""))
            return status

    def control(self, data):
        with self.lock:
            self.update()
            action = data.get("action")
            self.record(action, **({"axis": data.get("axis"), "direction": data.get("direction")}
                                  if action == "jog_start" else {}))
            if action in ("manual_range_enable", "manual_range_disable", "initial_save"):
                if self.press or data.get("session_id") != self.session:
                    raise ValueError("Action requires an idle current session")
                if self.options.get(action + "_failure"):
                    raise ValueError(action + " rejected by offline fixture")
                if action == "manual_range_enable":
                    if data.get("confirm_range") is not True:
                        raise ValueError("Range confirmation missing")
                    if self.mode == "hardware" and not (data.get("workspace_clear") and data.get("stop_ready")):
                        raise ValueError("Physical confirmations missing")
                    self.wide = True
                    self.options["orphan"] = False
                    self.record("range_enabled", mode=self.mode)
                elif action == "manual_range_disable":
                    self.wide = False
                    self.options["orphan"] = False
                    self.record("range_disabled")
                else:
                    matched = abs(self.positions[1]-3072) <= 4 and abs(self.positions[3]-2048) <= 4
                    self.record("save_flags", confirm_save=data.get("confirm_save"), accept_actual=data.get("accept_actual", False))
                    if data.get("confirm_save") is not True or (not matched and data.get("accept_actual") is not True):
                        raise ValueError("Shoulder or elbow target not reached")
                    self.saved[self.mode] = dict(schema=1, mode=self.mode, saved_at="2026-11-28T08:00:00+00:00",
                        angle_convention=CONVENTION, firmware="simulation" if self.mode == "simulation" else "roarm-servo-console-0.3.6",
                        device_profile="offline-fixture", positions=dict(zip(IDS,self.positions)),
                        angles=self.angles(), requested_angles=dict(shoulder=90, elbow=90), target_matched=matched)
                    self.record("initial_saved", mode=self.mode)
                return {"accepted": True}, self.options.get(action + "_ack_ms", 0) / 1000
            if action == "mode":
                self.mode = data["mode"]
                self.connected = False
                self.wide = False
                return {"accepted": True}, 0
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
                if self.options.get("control_issue", {}).get("can_recover_manual_hold"):
                    self.record("recovery_flags", recover_manual_hold=data.get("recover_manual_hold"), allow_hold=data.get("allow_hold"))
                    if not all(data.get(k) is True for k in ("recover_manual_hold","allow_hold","workspace_clear","stop_ready")):
                        raise ValueError("Recovery confirmations missing")
                    self.options.pop("control_issue",None)
                    self.fault=False
                self.connected = True
            elif action not in ("refresh", "plan", "diagnose"):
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
            if path.startswith("/api/jobs/"):
                if fixture.options.get("job_read_failure"):
                    return self.reply(dict(ok=False, error="Offline job status unavailable"), 503)
                with fixture.lock:
                    job = fixture.jobs[path.rsplit("/", 1)[-1]]
                    if fixture.options.get("job_pending"):
                        value = dict(state="running")
                    elif fixture.options.get("job_failure"):
                        value = dict(state="failed", error="Offline job rejected")
                    else:
                        value = dict(state="completed", result=job)
                return self.reply(dict(ok=True, result=value))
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
                if self.path == "/fixture/state":
                    with fixture.lock:
                        for key in ("wide", "mode", "connected", "positions"):
                            if key in data:
                                setattr(fixture, key, data[key])
                        fixture.options.update(data.get("options", {}))
                    return self.reply(dict(ok=True))
                if self.path != "/api/control" or self.headers.get("X-Arm-Token") != fixture.token:
                    return self.reply(dict(ok=False, error="Rejected"), 403)
                result, delay = fixture.control(data)
                if fixture.options.get(data.get("action", "") + "_lost_reply"):
                    self.connection.shutdown(2)
                    self.connection.close()
                    return
                if delay:
                    time.sleep(delay)
                if fixture.options.get("jobs") and data["action"] in ("manual_range_enable", "manual_range_disable", "initial_save"):
                    with fixture.lock:
                        key = str(len(fixture.jobs) + 1)
                        fixture.jobs[key] = result
                    result = dict(job_id=key)
                self.reply(dict(ok=True, result=result))
            except (ValueError, KeyError) as error:
                self.reply(dict(ok=False, error=str(error)), 409)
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
