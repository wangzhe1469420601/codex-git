"""Independent local workbench. Startup never opens serial or camera devices."""
from __future__ import annotations
import argparse
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import mimetypes
from pathlib import Path
import secrets
import signal
import shutil
import sys
import threading
import time
from urllib.parse import urlparse, parse_qs
import webbrowser
import urllib.request
from backend.control import ControlService
from backend.camera import CameraService

from studio_version import VERSION
ROOT = Path(sys.executable).resolve().parent if getattr(sys, "frozen", False) else Path(__file__).resolve().parent
RESOURCES = Path(getattr(sys, "_MEIPASS", ROOT))

class Jobs:
    def __init__(self):
        self.lock = threading.Lock()
        self.pool = ThreadPoolExecutor(max_workers=3, thread_name_prefix="arm-work")
        self.items, self.active = {}, {}
    def submit(self, group, action, function):
        with self.lock:
            if group in self.active:
                raise ValueError("该设备的上一项任务尚未结束；可先停止当前任务")
            key = secrets.token_hex(10)
            self.items[key] = dict(job_id=key, group=group, action=action, state="running", started=time.time())
            self.active[group] = key
            done = [k for k, v in self.items.items() if v["state"] != "running"]
            for k in done[:-40]:
                self.items.pop(k, None)
        def run():
            try:
                update = dict(state="completed", result=function())
            except Exception as exc:
                update = dict(state="failed", error=str(exc) or type(exc).__name__)
            with self.lock:
                self.items[key].update(update, finished=time.time())
                if self.active.get(group) == key:
                    self.active.pop(group, None)
        self.pool.submit(run)
        return {"job_id": key}
    def get(self, key):
        with self.lock:
            if key not in self.items:
                raise ValueError("任务记录不存在或已经过期")
            return dict(self.items[key])
    def snapshot(self):
        with self.lock:
            return [dict(self.items[k]) for k in self.active.values()]
    def close(self):
        self.pool.shutdown(wait=True, cancel_futures=True)

class Application:
    def __init__(self, root=ROOT, resources=RESOURCES, control=None, camera=None):
        self.root, self.resources = Path(root), Path(resources)
        (self.root / "data").mkdir(parents=True, exist_ok=True)
        for source in (self.resources / "profiles").glob("*.json"):
            target = self.root / "profiles" / source.name
            if not target.exists():
                target.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(source, target)
        self.control = control if control is not None else ControlService(self.root)
        self.camera = camera if camera is not None else CameraService(self.root)
        self.jobs, self.token = Jobs(), secrets.token_urlsafe(32)
        self.camera_plans, self.observations = {}, {}
        self.camera_revision = 0
        self.closing = False
    def status(self):
        return dict(version=VERSION, control=self.control.status(), camera=self.camera.status(), jobs=self.jobs.snapshot(), closing=self.closing)
    def camera_action(self, action, payload):
        if action == "example_calibration":
            if self.camera.status().get("mode") != "demo":
                raise ValueError("示例标定只可用于演示画面")
            document = json.loads((self.resources / "profiles/camera-calibration-example.json").read_text(encoding="utf-8"))
            result = self.camera.command("calibration", {"document": document})
            self.camera_revision += 1
            return result
        revision = self.camera_revision
        result = self.camera.command(action, payload)
        if action in {"start", "stop", "calibration"}:
            self.camera_revision += 1
        if action == "sample" and isinstance(result, dict):
            if revision != self.camera_revision:
                raise ValueError("Camera configuration changed during sampling")
            key = secrets.token_hex(12)
            self.observations = {key: dict(result=result, created=time.monotonic(), camera_state=self.camera.status(), revision=revision)}
            result = dict(result, observation_id=key)
        return result
    def control_action(self, action, payload, expected_epoch=None):
        observation = None
        if action == "plan" and payload.get("camera_observation_id"):
            observation = self.observations.get(payload["camera_observation_id"])
            if not observation:
                raise ValueError("图像选点记录已过期，请重新冻结画面并取点")
            sample = observation["result"]
            if sample.get("points_base_mm") is None:
                raise ValueError("相机到机械臂的标定尚未通过，不能使用相机坐标代替基座坐标")
            if payload.get("points_mm") != sample["points_base_mm"]:
                raise ValueError("图像路径已被修改，请重新取点")
            if self.control.status().get("mode") == "hardware" and not sample.get("usable_for_robot"):
                raise ValueError(sample.get("reason") or "图像观察不能用于实机")
        if action == "execute" and payload.get("plan_id") in self.camera_plans:
            observation = self.camera_plans[payload["plan_id"]]
            if self.control.status().get("mode") == "hardware":
                state = self.camera.status()
                if (time.monotonic() - observation["created"] + observation["result"].get("age_ms", 2000) / 1000 > 2
                    or observation["revision"] != self.camera_revision
                    or state.get("frozen_id") != observation["camera_state"].get("frozen_id")
                    or state.get("age_ms") is None or state.get("age_ms") > 2000
                    or not observation["result"].get("usable_for_robot")
                    or state.get("mode") != "live" or not state.get("running") or not state.get("calibrated")
                    or state.get("identity") != observation["camera_state"].get("identity")):
                    raise ValueError("图像观察过期或相机状态变化，实机执行前需要重新取点")
        result = self.control.command(action, payload, expected_epoch=expected_epoch)
        if action == "plan" and observation and isinstance(result, dict) and result.get("plan_id"):
            self.camera_plans = {result["plan_id"]: observation}
        return result
    def dispatch(self, family, payload):
        if self.closing:
            raise ValueError("程序正在结束控制并关闭")
        action = payload.pop("action", None)
        if not isinstance(action, str):
            raise ValueError("需要明确的操作名称")
        if family == "control":
            if action in {"stop", "jog_start", "jog_keepalive", "jog_stop"}:
                return self.control_action(action, payload)
            if action in {"end", "disconnect"}:
                self.control.request_end(payload)
                return self.jobs.submit("session-end", action, lambda: self.control_action(action, payload))
            epoch = self.control.capture_epoch()
            return self.jobs.submit("control", action, lambda: self.control_action(action, payload, expected_epoch=epoch))
        if family == "camera":
            group = "camera-stop" if action == "stop" else "camera"
            return self.jobs.submit(group, action, lambda: self.camera_action(action, payload))
        raise ValueError("未知操作入口")
    def close(self):
        self.closing = True
        errors = []
        try:
            self.control.command("stop", {})
        except Exception as exc:
            errors.append(str(exc))
        self.jobs.close()
        for service in (self.control, self.camera):
            try:
                service.shutdown()
            except Exception as exc:
                errors.append(str(exc))
        report = dict(closed_utc=datetime.now(timezone.utc).isoformat(), control=self.control.status(), errors=errors,
                      policy="Normal shutdown never sends torque-disable")
        (self.root / "data/last-shutdown.json").write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")
        runtime = self.root / "data/runtime.json"
        try:
            if json.loads(runtime.read_text(encoding="utf-8")).get("token") == self.token:
                runtime.write_text(json.dumps({"running": False}), encoding="utf-8")
        except (OSError, ValueError):
            pass

def handler_for(application):
    class Handler(BaseHTTPRequestHandler):
        server_version = "ArmStudio/1.0"
        def log_message(self, *_):
            pass
        def permitted_origin(self):
            port = self.server.server_address[1]
            allowed = {f"127.0.0.1:{port}", f"localhost:{port}"}
            return (self.headers.get("Host") in allowed
                    and (self.headers.get("Origin") is None or self.headers.get("Origin") in {"http://" + x for x in allowed})
                    and self.headers.get("Sec-Fetch-Site", "none") != "cross-site")
        def send_bytes(self, value, content_type, status=200):
            self.send_response(status)
            for key, item in {"Content-Type": content_type, "Content-Length": str(len(value)), "Cache-Control": "no-store",
                "X-Content-Type-Options": "nosniff", "Referrer-Policy": "no-referrer",
                "Content-Security-Policy": "default-src 'self'; img-src 'self' blob: data:; style-src 'self'; script-src 'self'; connect-src 'self'; frame-ancestors 'none'"}.items():
                self.send_header(key, item)
            self.end_headers()
            try:
                self.wfile.write(value)
            except (BrokenPipeError, ConnectionResetError):
                pass
        def send_json(self, value, status=200):
            self.send_bytes(json.dumps(value, ensure_ascii=False, allow_nan=False).encode("utf-8"), "application/json; charset=utf-8", status)
        def do_GET(self):
            if not self.permitted_origin():
                self.send_json(dict(ok=False, error="Local origin required"), 403)
                return
            parsed = urlparse(self.path)
            try:
                if parsed.path == "/api/bootstrap":
                    self.send_json(dict(ok=True, result=dict(token=application.token, status=application.status())))
                elif parsed.path == "/api/status":
                    self.send_json(dict(ok=True, result=application.status()))
                elif parsed.path.startswith("/api/jobs/"):
                    self.send_json(dict(ok=True, result=application.jobs.get(parsed.path.rsplit("/", 1)[-1])))
                elif parsed.path == "/api/camera.jpg":
                    kind = parse_qs(parsed.query).get("kind", ["color"])[0]
                    if kind not in {"color", "depth", "frozen"}:
                        raise ValueError("Unknown image kind")
                    image = application.camera.jpeg(kind)
                    if image is None:
                        self.send_json(dict(ok=False, error="No camera frame"), 404)
                    else:
                        self.send_bytes(image, "image/jpeg")
                else:
                    base = (application.resources / "static").resolve()
                    path = (base / ("index.html" if parsed.path == "/" else parsed.path.lstrip("/"))).resolve()
                    if not path.is_relative_to(base) or not path.is_file():
                        self.send_json(dict(ok=False, error="Not found"), 404)
                    else:
                        mime = "text/javascript" if path.suffix == ".js" else mimetypes.guess_type(path)[0] or "application/octet-stream"
                        self.send_bytes(path.read_bytes(), mime)
            except Exception as exc:
                self.send_json(dict(ok=False, error=str(exc)), 400)
        def do_POST(self):
            if not self.permitted_origin() or not secrets.compare_digest(self.headers.get("X-Arm-Token", ""), application.token):
                # Consume a bounded body before closing. On Windows, closing with
                # unread request bytes can reset the socket and hide the 403 reply.
                try:
                    length = int(self.headers.get("Content-Length", "0"))
                    if 0 < length <= 1000000:
                        self.connection.settimeout(1)
                        self.rfile.read(length)
                except (ValueError, OSError):
                    pass
                self.send_json(dict(ok=False, error="Local session token required"), 403)
                return
            try:
                if self.headers.get("Content-Type", "").split(";")[0].strip() != "application/json":
                    raise ValueError("JSON content required")
                length = int(self.headers.get("Content-Length", "0"))
                if not 1 <= length <= 1000000:
                    raise ValueError("Invalid request size")
                def invalid_constant(_):
                    raise ValueError("Non-finite JSON")
                payload = json.loads(self.rfile.read(length), parse_constant=invalid_constant)
                if not isinstance(payload, dict):
                    raise ValueError("JSON object required")
                family = {"/api/control": "control", "/api/camera": "camera"}.get(self.path)
                if self.path == "/api/shutdown":
                    application.closing = True
                    application.control.command("stop", {})
                    self.send_json(dict(ok=True, result={"closing": True}))
                    threading.Thread(target=self.server.shutdown, daemon=True).start()
                elif family:
                    self.send_json(dict(ok=True, result=application.dispatch(family, payload)))
                else:
                    self.send_json(dict(ok=False, error="Not found"), 404)
            except Exception as exc:
                self.send_json(dict(ok=False, error=str(exc)), 400)
    return Handler

def reuse_existing(port, open_browser):
    try:
        saved = json.loads((ROOT / "data/runtime.json").read_text(encoding="utf-8"))
        expected = f"http://127.0.0.1:{port}"
        if not saved.get("running") or saved.get("url") != expected:
            return False
        with urllib.request.urlopen(expected + "/api/status", timeout=2) as response:
            state = json.load(response)
        if not state.get("ok") or state.get("result", {}).get("version") != VERSION:
            return False
        if open_browser:
            webbrowser.open(expected)
        return True
    except (OSError, ValueError, KeyError):
        return False

def serve(port=8766, open_browser=False):
    application = Application()
    server = ThreadingHTTPServer(("127.0.0.1", port), handler_for(application))
    address = f"http://127.0.0.1:{server.server_address[1]}"
    (application.root / "data/runtime.json").write_text(json.dumps(dict(running=True, url=address, token=application.token, version=VERSION)), encoding="utf-8")
    if sys.stdout:
        print(f"Arm Studio {VERSION}: {address}", flush=True)
    if open_browser:
        webbrowser.open(address)
    def stop_handler(*_):
        threading.Thread(target=server.shutdown, daemon=True).start()
    signal.signal(signal.SIGINT, stop_handler)
    signal.signal(signal.SIGTERM, stop_handler)
    try:
        server.serve_forever(poll_interval=0.2)
    finally:
        application.close()
        server.server_close()

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Independent local robot workbench")
    parser.add_argument("--port", type=int, default=8766)
    parser.add_argument("--open", action="store_true")
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args()
    try:
        open_browser = not args.no_browser and (args.open or getattr(sys, "frozen", False))
        if not reuse_existing(args.port, open_browser):
            serve(args.port, open_browser)
    except Exception as exc:
        (ROOT / "data").mkdir(exist_ok=True)
        (ROOT / "data/startup-error.txt").write_text(f"{type(exc).__name__}: {exc}\n", encoding="utf-8")
        if sys.stderr:
            print(f"Startup failed: {exc}", file=sys.stderr)
        raise SystemExit(1)
