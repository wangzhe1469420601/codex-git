"""Read three dev14 snapshots and any active fault event; never request motion."""
import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "client"))
from arm_absolute_client.transport import SerialTransport


def redact(value):
    if isinstance(value, dict):
        return {key: redact(item) for key, item in value.items()
                if key not in {"session_id", "session", "token", "press_id"}}
    if isinstance(value, list):
        return [redact(item) for item in value]
    return value


def observe(link, pause=time.sleep, *, read_goals=False):
    report = dict(schema="power-return-observation/1", date=datetime.now(timezone.utc).isoformat(),
                  operations=[], observations=[], motion_commands=0, recovery_commands=0,
                  serial_closed=False, read_completed=False)
    try:
        link.open()
        for operation in ("hello", "status", "status"):
            report["operations"].append(operation)
            status = link.request(operation)
            report["observations"].append(redact(status))
            if status["firmware"] != "2.0.0-rc.9-dev.14":
                raise ValueError("Unexpected firmware; no further requests")
            if status["lease"]:
                raise ValueError("Another control lease is active; no further requests")
            if operation == "hello" or len(report["observations"]) < 3:
                pause(0.25)
        if status["fault_active"]:
            event_id = status["fault_event_id"]
            report["operations"].append("fault_event")
            report["fault_event"] = redact(link.request("fault_event", event_id=event_id))
        elif read_goals:
            report["operations"].append("safety")
            report["safety"] = redact(link.request("safety"))
        report["read_completed"] = True
    except Exception as error:
        known_messages = {
            "Unexpected firmware; no further requests",
            "Another control lease is active; no further requests",
        }
        message = str(error)
        if message not in known_messages:
            # Transport exception text can embed a reply with session fields.
            message = "Read-only observation failed; no retry or control command was sent"
        report["error"] = {"type": type(error).__name__, "message": message}
    finally:
        link.close()
        report["serial_closed"] = True
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", action="store_true")
    parser.add_argument("--port", default="COM3")
    parser.add_argument("--read-goals", action="store_true", help="Read goal registers through the safety diagnostics endpoint")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if not args.run:
        print(json.dumps(dict(device_access=False, operations=["hello", "status", "status", "fault_event if active"], read_goals=args.read_goals, motion_commands=0)))
        return 0
    if args.output is None or args.output.exists():
        parser.error("A new output path is required")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    # Reserve the report before serial access. Failed observations remain recorded.
    with args.output.open("x", encoding="utf-8", newline="\n") as stream:
        stream.write('{"phase":"reserved"}\n')
    report = observe(SerialTransport(args.port, timeout=3.0), read_goals=args.read_goals)
    args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8", newline="\n")
    summary = {key: report[key] for key in ("operations", "motion_commands", "recovery_commands", "serial_closed", "read_completed")}
    if "error" in report:
        summary["error"] = report["error"]
    summary["observations"] = [{key: item.get(key) for key in (
        "firmware", "state", "phase", "reason", "powered", "supply_mv", "stationary",
        "reached", "torque_on", "feedback_valid", "positions", "home", "fault_active",
        "fault_event_id", "target_writes", "hold_writes", "startup_attempts", "home_feedback")}
        for item in report["observations"]]
    if "fault_event" in report:
        summary["fault_event"] = report["fault_event"]
    if "safety" in report:
        summary["motion_precision"] = report["safety"].get("motion_precision")
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return 0 if report["read_completed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
