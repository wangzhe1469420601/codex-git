"""One absolute move with explicit execution, bounded observation and no retries."""
from __future__ import annotations

import copy
import time
from typing import Callable

from .protocol import (
    BoardRejected, CONFIRMATIONS, PROFILE_LIMITS, REQUIRED_CAPABILITIES, ProtocolError,
    boot_fingerprint, supported_capabilities, validate_status,
)
from .transport import SerialTransport

AXIS_INDEX = {"base": 0, "shoulder": 1, "elbow": 3, "wrist": 4}


def redact(value):
    if isinstance(value, dict):
        return {key: redact(item) for key, item in value.items()
                if key not in {"session_id", "token", "access_token", "secret"}}
    if isinstance(value, list):
        return [redact(item) for item in value]
    return value


def plan(axis: str, target: int, speed: int = 40, acceleration: int = 2) -> dict:
    if axis not in AXIS_INDEX:
        raise ValueError("Axis must be base, shoulder, elbow or wrist")
    if type(target) is not int or not PROFILE_LIMITS[AXIS_INDEX[axis]][0] <= target <= PROFILE_LIMITS[AXIS_INDEX[axis]][1]:
        raise ValueError("Target is outside the published provisional axis limits")
    if type(speed) is not int or not 1 <= speed <= 200:
        raise ValueError("Speed must be an integer from 1 to 200 ticks/s")
    if type(acceleration) is not int or not 1 <= acceleration <= 20:
        raise ValueError("Acceleration must be an integer from 1 to 20")
    affected = {AXIS_INDEX[axis]: target}
    if axis == "shoulder":
        affected[2] = 4096 - target
        if not PROFILE_LIMITS[2][0] <= affected[2] <= PROFILE_LIMITS[2][1]:
            raise ValueError("Shoulder follower target is outside its provisional limits")
    return {
        "schema": "arm-absolute-move-plan/1", "mode": "plan", "device_access": False,
        "command": {"op": "move_axis", "axis": axis, "target": target,
                    "speed": speed, "acceleration": acceleration},
        "affected_indices": affected, "required_capability": "absolute_axis_motion",
        "arrival_tolerance_ticks": 8, "automatic_retry": False,
        "automatic_recovery": False, "home_command": False,
        "execution_requirements": ["--execute", "--port", "--workspace-clear", "--physical-stop-ready", "--output"],
        "hardware_acceptance": "pending",
    }


def serial_metadata():
    """Read OS device metadata without opening ports; imported only for execution."""
    from serial.tools import list_ports
    return list(list_ports.comports())


def checked_port(port: str, devices) -> dict:
    if not isinstance(port, str) or not port:
        raise ValueError("An explicit serial port is required")
    matches = [item for item in devices if str(item.device).casefold() == port.casefold()]
    if len(matches) != 1 or matches[0].vid != 0x10C4 or matches[0].pid != 0xEA60:
        raise ValueError("Selected port is not the expected CP210x device (VID 10C4, PID EA60)")
    item = matches[0]
    return {"device": item.device, "vid": item.vid, "pid": item.pid,
            "description": getattr(item, "description", "")}


def execute(
    motion_plan: dict, *, port: str, workspace_clear: bool, physical_stop_ready: bool,
    transport_factory: Callable = SerialTransport, metadata_provider: Callable = serial_metadata,
    clock: Callable = time.monotonic, sleep: Callable = time.sleep,
    motion_timeout: float = 130.0, acquire_timeout: float = 5.0, cleanup_timeout: float = 3.0,
) -> dict:
    """Execution only. Callers must select it explicitly; no recovery or retry exists."""
    if workspace_clear is not True or physical_stop_ready is not True:
        raise ValueError("Execution requires a clear workspace and physical-stop readiness")
    command = motion_plan["command"]
    verified_plan = plan(command["axis"], command["target"], command["speed"], command["acceleration"])
    if not 0 < motion_timeout <= 130 or not 0 < acquire_timeout <= 5 or not 0 < cleanup_timeout <= 5:
        raise ValueError("Timeouts must be positive and within the bounded execution limits")
    report = {**verified_plan, "schema": "arm-absolute-move-result/1", "mode": "execute",
              "ok": False, "device_access": False, "move_attempts": 0, "begin_attempts": 0,
              "first_fault": None, "first_failure": None, "events": [],
              "cleanup": {"end_attempts": 0, "stationary_verified": False, "port_closed": False}}
    transport = None
    latest = None
    identity = None
    begin_attempted = False
    started = clock()

    def record(kind, value):
        report["events"].append({"elapsed_s": clock() - started, "kind": kind, "value": redact(copy.deepcopy(value))})

    def remember(status):
        nonlocal latest
        latest = copy.deepcopy(status)
        if report["first_fault"] is None and isinstance(status.get("fault"), dict):
            report["first_fault"] = redact(copy.deepcopy(status["fault"]))

    def request(op, **fields):
        record("request", {"op": op, "fields": fields})
        try:
            value = transport.request(op, **fields)
        except BoardRejected as error:
            remember(error.status)
            record("rejected", {"op": op, "reason": str(error), "status": error.status})
            raise
        remember(value)
        record("status", value)
        return value

    def health(status, *, allow_fault=False):
        validate_status(status)
        if status.get("session_id") != identity:
            raise ProtocolError("Board session changed; control is not resumed")
        if status["board"].lower().replace("_", "-").replace(" ", "-") not in {"roarm-m2", "waveshare-roarm-m2"}:
            raise ProtocolError("Unexpected board identity")
        if (REQUIRED_CAPABILITIES | {"absolute_axis_motion"}) - supported_capabilities(status):
            raise ProtocolError("Firmware lacks absolute_axis_motion; no legacy fallback is allowed")
        if not allow_fault and (status.get("fault_active") is not False or status["state"] == "fault"):
            raise RuntimeError("Board fault: " + str(status.get("reason")))
        if (not status["powered"] or not status["feedback_valid"] or status["feedback_age_ms"] > 250
                or not status["profile_verified"] or not status["torque_on"] or not all(status["torques"])
                or not 9500 <= status["supply_mv"] <= 12600):
            raise RuntimeError("Fresh healthy powered torque-on feedback is required")
        for index, sample in enumerate(status["samples"]):
            raw = sample.get("raw")
            if (sample.get("valid") is not True or sample.get("error") != 0
                    or not isinstance(raw, list) or len(raw) != 15 or raw[9] != 0):
                raise RuntimeError("Invalid servo feedback")
            low, high = status["limits"][index]
            allowed_low, allowed_high = PROFILE_LIMITS[index]
            if not allowed_low <= low <= status["positions"][index] <= high <= allowed_high:
                raise RuntimeError("Actual position or board limits exceed the permitted range")

    def quiet(status):
        return (status["stationary"] and not any(status["moving"])
                and all(abs(speed) <= 3 for speed in status["speeds"]))

    try:
        report["port"] = checked_port(port, metadata_provider())
        transport = transport_factory(port)
        report["device_access"] = True
        transport.open()
        status = request("hello")
        identity = status.get("session_id")
        if not isinstance(identity, str) or len(identity) < 16:
            raise ProtocolError("Missing current board session identity")
        report["boot_fingerprint"] = boot_fingerprint(status)
        health(status)
        if status["lease"] or status["state"] not in {"ready", "cancelled"} or not quiet(status):
            raise RuntimeError("Board must be idle, stationary and free of an existing lease")
        for index, target in verified_plan["affected_indices"].items():
            if not status["limits"][index][0] <= target <= status["limits"][index][1]:
                raise ValueError("Requested target is outside current board limits")
        report["initial_status"] = redact(copy.deepcopy(status))
        begin_attempted = True  # Mark before I/O: a lost acknowledgement does not prove no write.
        report["begin_attempts"] += 1
        status = request("begin", **CONFIRMATIONS, full_range=True)
        deadline = clock() + acquire_timeout
        while not status["lease"]:
            health(status)
            if clock() >= deadline:
                raise TimeoutError("Control acquisition deadline; no retry")
            sleep(0.025)
            status = request("status")
        health(status)
        if status["state"] != "manual" or not quiet(status):
            raise RuntimeError("Control acquisition did not produce stationary manual control")
        writes_before = status["target_writes"]
        report["move_attempts"] += 1
        status = request("move_axis", **{key: value for key, value in command.items() if key != "op"})
        health(status)
        deadline = clock() + motion_timeout
        while True:
            if clock() >= deadline:
                raise TimeoutError("Absolute move observation deadline; no retry")
            # Heartbeats include full current board status. No host threshold-release loop.
            sleep(0.025)
            status = request("heartbeat")
            health(status)
            if not status["lease"]:
                raise RuntimeError("Board control lease ended before arrival")
            if status["target_writes"] != writes_before + 1:
                raise RuntimeError("Unexpected target write count during single absolute move")
            if status["reached"] and quiet(status):
                if any(abs(status["positions"][index] - target) > 8
                       for index, target in verified_plan["affected_indices"].items()):
                    raise RuntimeError("Board arrival disagrees with the absolute target")
                report["arrival_status"] = redact(copy.deepcopy(status))
                report["arrival_error_ticks"] = {
                    str(index): status["positions"][index] - target
                    for index, target in verified_plan["affected_indices"].items()
                }
                report["ok"] = True
                break
    except BaseException as error:
        report["ok"] = False
        report["first_failure"] = {"type": type(error).__name__, "reason": str(error),
                                   "status": redact(copy.deepcopy(latest))}
    finally:
        if transport is not None:
            try:
                if begin_attempted:
                    report["cleanup"]["end_attempts"] += 1
                    try:
                        status = request("end")
                    except BoardRejected as error:
                        status = error.status
                        report["cleanup"]["end_rejected"] = str(error)
                    # A transport failure goes directly to close. Do not retry a possibly sent end.
                    until = clock() + cleanup_timeout
                    while True:
                        health(status, allow_fault=True)
                        if status.get("fault_active") is not False or status["state"] == "fault":
                            report["ok"] = False
                            report["cleanup"]["fault"] = {
                                "reason": str(status.get("reason")),
                                "fault_event_id": status.get("fault_event_id"),
                                "status": redact(copy.deepcopy(status)),
                            }
                            if report["first_failure"] is None:
                                report["first_failure"] = {
                                    "type": "BoardFaultDuringCleanup", "reason": str(status.get("reason")),
                                    "status": redact(copy.deepcopy(status)),
                                }
                        if not status["lease"] and quiet(status):
                            report["cleanup"]["stationary_verified"] = True
                            report["cleanup"]["final_status"] = redact(copy.deepcopy(status))
                            report["final_error_ticks"] = {
                                str(index): status["positions"][index] - target
                                for index, target in verified_plan["affected_indices"].items()
                            }
                            if report["ok"] and any(abs(error) > 8 for error in report["final_error_ticks"].values()):
                                report["ok"] = False
                                report["first_failure"] = {
                                    "type": "FinalPositionDrift",
                                    "reason": "Final stopped position exceeds 8-tick absolute target tolerance",
                                    "status": redact(copy.deepcopy(status)),
                                }
                            break
                        if clock() >= until:
                            raise TimeoutError("Stop observation deadline; physical stop remains unverified")
                        sleep(0.025)
                        status = request("status")
            except BaseException as error:
                report["cleanup"]["error"] = {"type": type(error).__name__, "reason": str(error)}
                report["ok"] = False
            finally:
                try:
                    transport.close()
                    report["cleanup"]["port_closed"] = True
                except BaseException as error:
                    report["cleanup"]["close_error"] = str(error)
                    report["ok"] = False
        report["elapsed_s"] = clock() - started
    return report
