"""One stored six-servo HOME command, with board-owned acceptance and arrival."""
from __future__ import annotations

import copy
import re
import time

from .protocol import (BoardRejected, CONFIRMATIONS, HOME, IDS, PROFILE_LIMITS,
                       REQUIRED_CAPABILITIES, ProtocolError, active_home_identity,
                       boot_fingerprint, supported_capabilities, validate_status)
from .runner import checked_port, redact, serial_metadata
from .transport import SerialTransport


FIRMWARE = "2.0.0-rc.9-dev.9"
CAPABILITY = "board_measured_home_compensation"


def home_plan(*, expected_home_table_id=None, expected_home_table_hash=None):
    if expected_home_table_id is not None and (not isinstance(expected_home_table_id, str) or not expected_home_table_id):
        raise ValueError("Expected HOME table ID must be non-empty text")
    if expected_home_table_hash is not None and not re.fullmatch(r"[0-9a-f]{64}", expected_home_table_hash):
        raise ValueError("Expected HOME table hash must be a lowercase SHA256")
    return {"schema": "arm-return-home-plan/1", "mode": "plan", "device_access": False,
            **active_home_identity(), "command": {"op": "home", **CONFIRMATIONS},
            "firmware": FIRMWARE, "required_capability": CAPABILITY,
            "host_compensation": False, "require_home_rule": True, "hold_seconds": 2.0,
            "expected_home_table_id": expected_home_table_id,
            "expected_home_table_hash": expected_home_table_hash,
            "arrival_tolerance_ticks": 8, "independent_settled_samples_required": 3,
            "automatic_retry": False, "automatic_recovery": False,
            "success_cleanup_writes": 0, "hardware_acceptance": "pending"}


def execute_home(*, port, workspace_clear, physical_stop_ready,
                 expected_home_table_id=None, expected_home_table_hash=None,
                 transport_factory=SerialTransport, metadata_provider=serial_metadata,
                 clock=time.monotonic, sleep=time.sleep,
                 motion_timeout=130.0, cleanup_timeout=3.0):
    if workspace_clear is not True or physical_stop_ready is not True:
        raise ValueError("Explicit workspace and physical-stop readiness required")
    if not 0 < motion_timeout <= 130 or not 0 < cleanup_timeout <= 5:
        raise ValueError("Invalid bounded HOME observation timeout")
    plan = home_plan(expected_home_table_id=expected_home_table_id,
                     expected_home_table_hash=expected_home_table_hash)
    if expected_home_table_id is None or expected_home_table_hash is None:
        raise ValueError("Frozen HOME table ID and hash are required for execution")
    report = {**plan, "schema": "arm-return-home-result/1", "mode": "execute",
              "ok": False, "home_attempts": 0, "first_fault": None, "first_failure": None,
              "events": [], "accepted_goals": None, "independent_settled_samples": 0,
              "cleanup": {"cancel_attempts": 0, "stationary_verified": False, "port_closed": False}}
    started = clock()
    link = None
    latest = None
    identity = None
    home_attempted = False
    wire_uncertain = False
    table_identity = None
    selection = None

    def error_text(error):
        text = str(error)
        for secret in (identity, getattr(link, "_session_id", None)):
            if isinstance(secret, str) and secret:
                text = text.replace(secret, "[redacted]")
        return text

    def record(kind, value):
        report["events"].append({"elapsed_s": clock() - started, "kind": kind,
                                 "value": redact(copy.deepcopy(value))})

    def remember(status):
        nonlocal latest
        latest = copy.deepcopy(status)
        if report["first_fault"] is None and isinstance(status.get("fault"), dict):
            report["first_fault"] = redact(copy.deepcopy(status["fault"]))

    def request(op, **fields):
        nonlocal wire_uncertain
        record("request", {"op": op, "fields": fields})
        wire_uncertain = True
        try:
            value = link.request(op, **fields)
        except BoardRejected as error:
            wire_uncertain = False
            remember(error.status)
            record("rejected", {"op": op, "reason": error_text(error), "status": error.status})
            raise
        wire_uncertain = False
        if op != "safety":
            remember(value)
        record("diagnostics" if op == "safety" else "status", value)
        return value

    def health(status, allow_fault=False):
        nonlocal table_identity
        validate_status(status)
        if status.get("session_id") != identity:
            raise ProtocolError("HOME board session changed")
        if status["board"].lower().replace("_", "-").replace(" ", "-") not in {"roarm-m2", "waveshare-roarm-m2"}:
            raise ProtocolError("Unexpected board identity")
        if status["firmware"] != FIRMWARE:
            raise ProtocolError("Unexpected HOME compensation firmware")
        if (REQUIRED_CAPABILITIES | {CAPABILITY}) - supported_capabilities(status):
            raise ProtocolError("Board lacks required HOME and feedback capabilities")
        b = status["board_compensation"]
        actual_identity = (b["table_id"], b["table_hash"], b["home_table_id"], b["home_table_hash"])
        if table_identity is not None and actual_identity != table_identity:
            raise ProtocolError("HOME compensation table identity changed")
        if (b["home_table_id"], b["home_table_hash"]) != (expected_home_table_id, expected_home_table_hash):
            raise ProtocolError("HOME compensation table identity mismatch")
        if table_identity is None:
            table_identity = actual_identity
            report["home_table"] = dict(table_id=b["home_table_id"], table_hash=b["home_table_hash"])
            report["axis_table"] = dict(table_id=b["table_id"], table_hash=b["table_hash"])
        if not allow_fault and (status.get("fault_active") is not False or status["state"] == "fault"):
            raise RuntimeError("Board fault: " + str(status.get("reason")))
        if (not status["powered"] or not status["feedback_valid"] or status["feedback_age_ms"] > 250
                or not status["profile_verified"] or not status["torque_on"] or not all(status["torques"])
                or not 9500 <= status["supply_mv"] <= 12600):
            raise RuntimeError("Fresh healthy powered torque-on feedback required")
        for i, sample in enumerate(status["samples"]):
            raw = sample.get("raw")
            if (sample.get("id") != IDS[i] or sample.get("valid") is not True or sample.get("error") != 0
                    or not isinstance(raw, list) or len(raw) != 15 or raw[9] != 0):
                raise RuntimeError("Invalid servo feedback")
            low, high = status["limits"][i]
            if not PROFILE_LIMITS[i][0] <= low <= status["positions"][i] <= high <= PROFILE_LIMITS[i][1]:
                raise RuntimeError("Actual position or board limits outside permitted range")

    def quiet(status):
        return (status["stationary"] and not any(status["moving"])
                and all(abs(value) <= 3 for value in status["speeds"]))

    def sample_times(status):
        times = tuple(sample.get("at_ms") for sample in status["samples"])
        if any(type(value) is not int or not 0 <= value <= 0xFFFFFFFF for value in times):
            raise ProtocolError("Missing per-servo feedback timestamps")
        return times

    def newer(times, previous):
        return all(0 < ((value - old) & 0xFFFFFFFF) < 0x80000000 for value, old in zip(times, previous))

    def errors(status):
        return [position - target for position, target in zip(status["positions"], HOME)]

    def require_counters(status):
        if status["target_writes"] != report["initial_status"]["target_writes"] + 1:
            raise RuntimeError("HOME must make exactly one target write")
        if status["hold_writes"] != report["initial_status"]["hold_writes"]:
            raise RuntimeError("Unexpected hold write during HOME")
        if status["lease"]:
            raise RuntimeError("HOME must run without a manual lease")

    def verify_selection(status, *, first=False):
        nonlocal selection
        b = status["board_compensation"]
        if b["source_mode"] != "home_auto" or any(value is None for value in b["matched_rule_ids"]):
            raise RuntimeError("HOME compensation rule was not selected")
        if b["requested_mask"] != 63 or b["requested_targets"] != list(HOME):
            raise ProtocolError("HOME requested target differs from the saved identity")
        if any(not low <= target <= high for target, (low, high) in zip(b["command_targets"], status["limits"])):
            raise ProtocolError("HOME compensated command exceeds live limits")
        if first:
            selection = copy.deepcopy(b)
            report["board_compensation"] = copy.deepcopy(b)
            report["requested_targets"] = list(HOME)
            report["command_targets"] = list(b["command_targets"])
            report["applied_offsets"] = list(b["applied_offsets"])
        elif b != selection:
            raise ProtocolError("HOME compensation selection changed")

    def verify_goals(status, baseline, *, final=False):
        samples = status["samples"]
        if all("goal_position" in sample for sample in samples):
            goals = [sample["goal_position"] for sample in samples]
            times = sample_times(status)
            evidence = {"source": "status", "goals": goals, "sample_times_ms": list(times)}
        else:
            diagnostic = request("safety").get("motion_precision")
            if not isinstance(diagnostic, dict) or diagnostic.get("feedback_valid") is not True:
                raise ProtocolError("Fresh HOME goal-register diagnostics unavailable")
            if diagnostic.get("arrival_tolerance_ticks") != 8:
                raise ProtocolError("Unexpected HOME arrival tolerance")
            axes = diagnostic.get("axes")
            if not isinstance(axes, list) or len(axes) != 6:
                raise ProtocolError("Incomplete HOME goal-register diagnostics")
            if any(axis.get("id") != IDS[i] or axis.get("valid") is not True for i, axis in enumerate(axes)):
                raise ProtocolError("Mismatched HOME goal-register servo identity")
            goals = [axis.get("goal_register") for axis in axes]
            times = tuple(axis.get("sample_at_ms") for axis in axes)
            if any(type(value) is not int or not 0 <= value <= 0xFFFFFFFF for value in times):
                raise ProtocolError("Missing HOME goal-register timestamps")
            evidence = {"source": "safety.motion_precision", "goals": goals,
                        "sample_times_ms": list(times)}
        current_times = sample_times(status)
        not_older_than_status = all(((value - current) & 0xFFFFFFFF) < 0x80000000
                                   for value, current in zip(times, current_times))
        if not newer(times, baseline) or not not_older_than_status or goals != selection["command_targets"]:
            raise RuntimeError("Six independent HOME goal registers were not accepted")
        report["accepted_goals"] = goals
        report["final_goal_acceptance" if final else "goal_acceptance"] = evidence
        return times

    try:
        report["port"] = checked_port(port, metadata_provider())
        link = transport_factory(port)
        report["device_access"] = True
        link.open()
        status = request("hello")
        identity = status.get("session_id")
        if not isinstance(identity, str) or len(identity) < 16:
            raise ProtocolError("Current HOME board session identity required")
        report["boot_fingerprint"] = boot_fingerprint(status)
        health(status)
        if status["lease"] or status["state"] not in {"ready", "cancelled"} or not quiet(status):
            raise RuntimeError("HOME requires idle stationary control without an existing lease")
        if any(not low <= target <= high for target, (low, high) in zip(HOME, status["limits"])):
            raise RuntimeError("Saved HOME is outside current board limits")
        report["initial_status"] = redact(copy.deepcopy(status))
        baseline = previous = sample_times(status)
        home_attempted = True
        report["home_attempts"] = 1
        status = request("home", **CONFIRMATIONS)
        health(status)
        require_counters(status)
        verify_selection(status, first=True)
        deadline = clock() + motion_timeout
        final_goal_times = None
        hold_started = None
        while True:
            if clock() >= deadline:
                raise TimeoutError("HOME observation deadline; no retry")
            sleep(.025)
            status = request("status")
            health(status)
            require_counters(status)
            verify_selection(status)
            times = sample_times(status)
            if not newer(times, previous):
                continue
            previous = times
            if report["accepted_goals"] is None:
                verify_goals(status, baseline)
            elif all("goal_position" in sample for sample in status["samples"]):
                if [sample["goal_position"] for sample in status["samples"]] != selection["command_targets"]:
                    raise RuntimeError("HOME goal registers changed during observation")
            residuals = errors(status)
            if status["reached"] and quiet(status):
                if status["state"] != "ready" or status["phase"] != "ready":
                    raise RuntimeError("HOME reached feedback is not in the terminal ready state")
                if any(abs(value) > 8 for value in residuals):
                    raise RuntimeError("HOME arrival disagrees with one or more saved servo targets")
                report["independent_settled_samples"] += 1
                if report["independent_settled_samples"] == 3:
                    report["arrival_status"] = redact(copy.deepcopy(status))
                    report["arrival_error_ticks"] = residuals
                    hold_started = clock()
                    report["hold_start_elapsed_s"] = hold_started - started
                elif hold_started is not None and clock() - hold_started >= 2.0 and final_goal_times is None:
                    final_goal_times = verify_goals(status, baseline, final=True)
                elif final_goal_times is not None and newer(times, final_goal_times):
                    report["final_status"] = redact(copy.deepcopy(status))
                    report["final_error_ticks"] = residuals
                    report["hold_end_elapsed_s"] = clock() - started
                    report["cleanup"]["stationary_verified"] = True
                    report["ok"] = True
                    break
            else:
                if hold_started is not None:
                    raise RuntimeError("HOME hold is not stationary and reached")
                report["independent_settled_samples"] = 0
                final_goal_times = None
    except BaseException as error:
        report["first_failure"] = {"type": type(error).__name__, "reason": error_text(error),
                                   "status": redact(copy.deepcopy(latest))}
    finally:
        if link is not None:
            try:
                if home_attempted and not report["ok"]:
                    status = latest
                    if wire_uncertain:
                        try:
                            status = request("status")
                        except BaseException:
                            status = None
                    if status is not None:
                        # Lost feedback must not prevent cancelling this HOME.
                        # Check ownership first; verify health after the stop attempt.
                        if status.get("session_id") != identity:
                            raise ProtocolError("HOME session changed before cleanup; no control resumed")
                    active = status is None or status["state"] == "homing" or status["phase"] == "moving"
                    if active:
                        report["cleanup"]["cancel_attempts"] = 1
                        status = request("cancel")
                    until = clock() + cleanup_timeout
                    while True:
                        health(status, allow_fault=True)
                        if not status["lease"] and quiet(status) and status["state"] not in {"homing", "checking", "stopping"}:
                            report["cleanup"]["stationary_verified"] = True
                            report["cleanup"]["final_status"] = redact(copy.deepcopy(status))
                            report["final_error_ticks"] = errors(status)
                            break
                        if clock() >= until:
                            raise TimeoutError("HOME stop observation deadline; stop unverified")
                        sleep(.025)
                        status = request("status")
            except BaseException as error:
                report["cleanup"]["error"] = {"type": type(error).__name__, "reason": error_text(error)}
                report["ok"] = False
            finally:
                try:
                    link.close()
                    report["cleanup"]["port_closed"] = True
                except BaseException as error:
                    report["cleanup"]["close_error"] = error_text(error)
                    report["ok"] = False
        report["elapsed_s"] = clock() - started
    return report
