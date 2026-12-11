"""One reviewed base check; defaults to plan-only and never retries motion."""

import argparse
from datetime import datetime
import hashlib
import json
from pathlib import Path
import sys
import urllib.request


def redact(value):
    if isinstance(value, dict):
        return {k: redact(v) for k, v in value.items() if k not in {"session_id", "token", "access_token", "secret"}}
    if isinstance(value, (list, tuple)):
        return [redact(v) for v in value]
    return value


def check_start(status, plan):
    if status.get("firmware") != plan["firmware_expected"]:
        raise ValueError("Firmware changed; abort and review")
    if (status.get("fault_active") is not False or status.get("stationary") is not True
            or status.get("feedback_valid") is not True or status.get("feedback_age_ms", 9999) > 250
            or status.get("ids") != plan["expected_ids"]):
        raise ValueError("Fresh healthy stationary feedback required")
    positions = status["positions"]
    expected = plan["expected_start_positions_ticks"]
    if positions[0] != expected[0] or any(abs(a-b) > 2 for a,b in zip(positions[1:],expected[1:])):
        raise ValueError("Starting pose changed; abort and replan")


def check_drive(status):
    board = status["board_compensation"]
    if (board["requested_targets"][0] != 2073 or board["command_targets"][0] != 2073
            or board["applied_offsets"][0] != 0 or board["requested_mask"] != 1):
        raise ValueError("Unexpected drive target; end session")


def run_once(service, plan):
    """Service is supplied explicitly; this function has no serial constructor."""
    report = {"ok": False, "motion_attempts": 0, "motion": None, "error": None, "cleanup_error": None}
    try:
        before = service.open()
        check_start(before, plan)
        if before.get("lease") is not False:
            raise ValueError("Another control lease is active")
        service.begin(workspace_clear=True, physical_stop_ready=True)
        check_start(service.status(), plan)
        report["motion_attempts"] = 1
        result = service.move_axis("base", 2073, speed_ticks_s=22, acceleration_raw=1,
                                   maximum_displacement_ticks=34)
        report["motion"] = redact(result)
        if result.get("status") != "reached":
            raise ValueError("Motion did not report reached")
        final = service.end()
        report["final"] = redact(final)
        feedback = final["feedback"]
        positions = feedback["positions"]
        if (final.get("status") != "stopped" or not 2065 <= positions[0] <= 2081 or feedback.get("stationary") is not True
                or feedback.get("lease") is not False or feedback.get("fault_active") is not False
                or any(abs(a-b) > 8 for a,b in zip(positions[1:],before["positions"][1:]))):
            raise ValueError("Final target/stationarity/other-axis check failed")
        report["ok"] = True
    except BaseException as exc:
        report["error"] = {"type": type(exc).__name__, "message": str(exc)}
    finally:
        try:
            service.close()
        except BaseException as exc:
            report["cleanup_error"] = {"type": type(exc).__name__, "message": str(exc)}
            report["ok"] = False
        report["events"] = redact(service.events)
        report["rejected_ack"] = redact(getattr(getattr(service, "transport", None), "rejected_ack", None))
        report["port_closed"] = not service._opened
        report["stop_verified"] = service._stop_verified
        report["ok"] = report["ok"] and report["port_closed"] and report["stop_verified"]
    return report


def build_service(plan):
    """Called only after explicit execution confirmations and output reservation."""
    source = Path(plan["service_source"])
    if hashlib.sha256(source.read_bytes()).hexdigest() != plan["service_source_sha256"]:
        raise ValueError("Reviewed control service changed")
    sys.path.insert(0, str(source.parent.parent))
    from control.service import FIRMWARE, UnifiedControlService
    from arm_absolute_client.transport import SerialTransport
    from serial.tools import list_ports

    if FIRMWARE != plan["firmware_expected"]:
        raise ValueError("Client firmware binding changed")
    with urllib.request.urlopen("http://127.0.0.1:8766/api/status", timeout=5) as response:
        app = json.load(response)["result"]["control"]
    if app.get("connected") is not False or app.get("busy") is not False:
        raise ValueError("Existing control application is connected or busy")
    devices = [p for p in list_ports.comports() if p.device == "COM3"
               and (p.vid,p.pid,p.serial_number) == (0x10C4,0xEA60,"28304EDC926CEF11B738A3ADC169B110")]
    if len(devices) != 1:
        raise ValueError("Expected robot USB identity missing")

    class OneBaseTransport(SerialTransport):
        sent_motion = False
        latest = None
        rejected_ack = None

        def request(self, op, **fields):
            if op not in {"hello", "status", "begin", "heartbeat", "move_axis", "release", "end"}:
                raise ValueError("Operation outside first-motion scope")
            if op == "move_axis":
                if self.sent_motion or fields != {"axis":"base","target":2073,"speed":22,"acceleration":1}:
                    raise ValueError("Only one approved base target is allowed")
                check_start(self.latest, plan)
                self.sent_motion = True
            value = super().request(op, **fields)
            self.latest = value
            if op == "move_axis":
                try:
                    check_drive(value)
                except (ValueError, KeyError):
                    self.rejected_ack = redact(value)
                    raise
            return value

    return UnifiedControlService(OneBaseTransport("COM3", timeout=0.8), motion_timeout_s=10)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plan", default="config/first-base-check.plan.json")
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--confirm-motion", action="store_true")
    parser.add_argument("--workspace-clear", action="store_true")
    parser.add_argument("--physical-stop-ready", action="store_true")
    parser.add_argument("--board-secured", action="store_true")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args(argv)
    plan = json.loads(Path(args.plan).read_text(encoding="utf-8"))
    if not args.execute:
        print(json.dumps(plan, ensure_ascii=False, indent=2))
        return 0
    if not all((args.confirm_motion,args.workspace_clear,args.physical_stop_ready,args.board_secured,args.output)):
        parser.error("Execution needs motion confirmation, secured board, clear workspace, physical stop and new output")
    if plan["command"] != {"op":"move_axis","axis":"base","target":2073,"speed":22,"acceleration":1}:
        raise ValueError("Plan command differs from reviewed single action")
    with args.output.open("x", encoding="utf-8") as handle:
        report = {"started_at":datetime.now().astimezone().isoformat(),"plan":plan,"ok":False,"device_access":False}
        handle.write(json.dumps(report,ensure_ascii=False,indent=2));handle.flush()
        try:
            service = build_service(plan)
            report["device_access"] = True
            report.update(run_once(service,plan))
        except BaseException as exc:
            report["error"] = {"type":type(exc).__name__,"message":str(exc)}
        finally:
            handle.seek(0);handle.truncate()
            json.dump(redact(report),handle,ensure_ascii=False,indent=2,allow_nan=False)
    print(json.dumps({k:report.get(k) for k in ("ok","error","cleanup_error","port_closed","stop_verified")},ensure_ascii=False))
    return 0 if report["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
