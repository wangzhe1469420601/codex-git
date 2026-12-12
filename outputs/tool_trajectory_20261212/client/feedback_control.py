"""Preview one original-target feedback action; execution is always explicit."""
from __future__ import annotations

import argparse
from datetime import datetime, timedelta, timezone
import json
import math
import os
from pathlib import Path
import sys

from arm_absolute_client.protocol import AXES, HOME, HOME_HASH, PROFILE_LIMITS
from control.service import FIRMWARE, UnifiedControlService

AXIS_INDEX = {"base": 0, "shoulder": 1, "elbow": 3, "wrist": 4, "gripper": 5}
TICK_DEG = 360 / 4096
LEGACY_HOME = dict(targets_ticks=[2044, 2009, 2087, 2080, 2562, 2522],
    record_sha256="40768280a04ff4440a1bc20ae3fce03bb6149f9dc2e4ef2fe2923c88b7ebee2f",
    saved_at="2026-11-28T20:04:30+08:00", selectable_by_current_home_feedback=False)


def parser():
    p = argparse.ArgumentParser(description="Preview explicit axis/HOME feedback; default never opens a port")
    p.add_argument("--axis", choices=AXES)
    target = p.add_mutually_exclusive_group(required=True)
    target.add_argument("--target-ticks", type=int)
    target.add_argument("--angle-json", help='Inline {"axis":"elbow","home_deg":0}, or @file.json')
    target.add_argument("--home-feedback", action="store_true", help="Explicit independent saved HOME feedback; never the default")
    p.add_argument("--home-hash", help="Explicit frozen saved HOME identity required for --home-feedback")
    p.add_argument("--execute", action="store_true")
    p.add_argument("--port")
    p.add_argument("--workspace-clear", action="store_true")
    p.add_argument("--physical-stop-ready", action="store_true")
    p.add_argument("--allow-empty-gripper-close", action="store_true")
    p.add_argument("--empty-gripper", action="store_true", help="Explicitly confirm no object in the jaw for free closing")
    p.add_argument("--maximum-displacement-ticks", type=int,
                   help="Limit original target displacement of the leader only; drive can extend 32 ticks")
    p.add_argument("--output", type=Path, help="Required new file for execution; existing evidence is never overwritten")
    return p


def make_plan(args):
    if args.home_feedback:
        if args.axis is not None or args.maximum_displacement_ticks is not None or args.allow_empty_gripper_close:
            raise ValueError("HOME feedback does not accept axis/leader displacement/axis closing switches")
        if args.home_hash != HOME_HASH:
            raise ValueError("HOME feedback requires the explicitly selected current frozen HOME hash; legacy identity is protected")
        command = dict(op="home_feedback", expected_home_hash=HOME_HASH)
        if args.empty_gripper:
            command["empty_gripper_free_motion"] = True
        return dict(schema="arm-home-feedback-plan/1", mode="plan", device_access=False,
                    firmware_expected=FIRMWARE, command=command, home_hash=HOME_HASH,
                    requested_targets_ticks=list(HOME), protected_legacy_home=LEGACY_HOME,
                    speed_ticks_s=40, acceleration_raw=2, arrival_tolerance_ticks=8,
                    per_servo_offset_limit_ticks=32, per_update_limit_ticks=16,
                    maximum_synchronous_trim_updates=2, automatic_retry=False,
                    automatic_home=False, automatic_recovery=False, hardware_acceptance="pending")
    if args.home_hash is not None:
        raise ValueError("--home-hash applies only to the explicit --home-feedback mode")
    if args.angle_json is not None:
        if args.axis is not None:
            raise ValueError("--angle-json includes its own axis; do not combine --axis")
        text = Path(args.angle_json[1:]).read_text(encoding="utf-8-sig") if args.angle_json.startswith("@") else args.angle_json
        value = json.loads(text, parse_constant=lambda value: (_ for _ in ()).throw(ValueError("Nonfinite angle")))
        if not isinstance(value, dict) or set(value) != {"axis", "home_deg"} or value["axis"] not in AXES:
            raise ValueError("Angle JSON must contain exactly axis and home_deg")
        axis, angle = value["axis"], value["home_deg"]
        if type(angle) not in (int, float) or not math.isfinite(angle):
            raise ValueError("home_deg must be a finite number, not bool")
        index = AXIS_INDEX[axis]
        raw = HOME[index] + angle / TICK_DEG
    else:
        if args.axis is None:
            raise ValueError("--target-ticks requires --axis")
        axis, raw = args.axis, args.target_ticks
        index = AXIS_INDEX[axis]
        angle = (raw-HOME[index])*TICK_DEG
    low, high = PROFILE_LIMITS[index]
    if axis == "shoulder":
        low = max(low, 4096-PROFILE_LIMITS[2][1])
        high = min(high, 4096-PROFILE_LIMITS[2][0])
    if not low <= raw <= high:
        raise ValueError("Requested target exceeds the published profile/shoulder limits before rounding")
    ticks = int(round(raw))
    if args.allow_empty_gripper_close and (axis != "gripper" or not args.empty_gripper):
        raise ValueError("Free closing trim requires --axis gripper and --empty-gripper")
    if args.maximum_displacement_ticks is not None and not 1 <= args.maximum_displacement_ticks <= 4095:
        raise ValueError("Maximum displacement must be 1..4095 ticks")
    command = dict(op="move_axis_feedback", axis=axis, target=ticks, speed=40, acceleration=2)
    if args.allow_empty_gripper_close:
        command["empty_gripper_free_motion"] = True
    return dict(schema="arm-terminal-feedback-plan/1", mode="plan", device_access=False,
                firmware_expected=FIRMWARE, command=command,
                target_input_home_deg=angle, quantized_target_home_deg=(ticks-HOME[index])*TICK_DEG,
                published_limits_ticks=[low, high], arrival_tolerance_ticks=8,
                maximum_displacement_ticks=args.maximum_displacement_ticks,
                displacement_limit_scope="original_task_target_leader_only",
                dynamic_drive_extra_ticks=32,
                actual_motion_limit_guaranteed=False,
                shoulder_follower_target_ticks=4096-ticks if axis == "shoulder" else None,
                shoulder_follower_scope="independent_current_position_and_drive_margin_check_required" if axis == "shoulder" else None,
                automatic_retry=False, automatic_home=False, automatic_recovery=False,
                hardware_acceptance="pending")


def execute(plan, args, *, output_handle):
    if not (args.port and args.output and args.workspace_clear and args.physical_stop_ready):
        raise ValueError("Execution requires --port, --output, --workspace-clear and --physical-stop-ready")
    if output_handle.closed or "x" not in output_handle.mode:
        raise ValueError("A live exclusively reserved output handle is required before device access")
    # Installed dependencies are imported only after all explicit execution gates.
    from arm_absolute_client.runner import checked_port, serial_metadata
    from arm_absolute_client.transport import SerialTransport
    port = checked_port(args.port, serial_metadata())
    service = UnifiedControlService(SerialTransport(args.port, timeout=.65))
    report = dict(plan, schema="arm-terminal-feedback-result/1", mode="execute", ok=False,
                  recorded_at=datetime.now(timezone(timedelta(hours=8))).isoformat(),
                  port=port, device_access=False, result=None, failure=None, cleanup_failure=None)
    try:
        report["device_access"] = True
        service.open()
        cmd = plan["command"]
        if cmd["op"] == "home_feedback":
            report["result"] = service.home_feedback(workspace_clear=True, physical_stop_ready=True,
                expected_home_hash=plan["home_hash"],
                empty_gripper_free_motion=cmd.get("empty_gripper_free_motion", False))
        else:
            service.begin(workspace_clear=True, physical_stop_ready=True)
            report["result"] = service.move_axis_feedback(
                cmd["axis"], cmd["target"],
                empty_gripper_free_motion=cmd.get("empty_gripper_free_motion", False),
                maximum_displacement_ticks=plan["maximum_displacement_ticks"])
        report["ok"] = report["result"]["status"] == "reached"
    except BaseException as error:
        report["failure"] = dict(type=type(error).__name__, code=getattr(error, "code", str(error)))
    finally:
        try:
            service.close()
        except BaseException as error:
            report["cleanup_failure"] = dict(type=type(error).__name__, code=getattr(error, "code", str(error)))
            report["ok"] = False
        report["port_closed"] = not service._opened
        report["stop_verified"] = service._stop_verified
        report["events"] = service.events
        report["final_status"] = service.snapshot()
        report["fault"] = report["final_status"].get("fault") if report["final_status"] else None
        report["stop_evidence"] = report["final_status"].get("stop_evidence") if report["final_status"] else None
    return report


def write_reserved_record(handle, record):
    """Write through the original exclusive handle; never reopen/overwrite a path."""
    text = json.dumps(record, ensure_ascii=False, indent=2, allow_nan=False) + "\n"
    handle.seek(0)
    handle.write(text)
    handle.truncate()
    handle.flush()
    os.fsync(handle.fileno())
    return text


def main(argv=None):
    p = parser()
    args = p.parse_args(argv)
    try:
        plan = make_plan(args)
        if args.execute and not (args.port and args.output and args.workspace_clear and args.physical_stop_ready):
            raise ValueError("Execution requires --port, --output, --workspace-clear and --physical-stop-ready")
        if args.execute and args.home_feedback and not args.empty_gripper:
            raise ValueError("HOME feedback execution requires explicit --empty-gripper free-motion permission")
        if args.execute:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            with args.output.open("x+", encoding="utf-8") as handle:
                result = dict(plan, schema="arm-terminal-feedback-result/1", mode="execute",
                              ok=False, execution_state="reserved", device_access=False)
                # This initial write/flush must succeed before imports, discovery or serial open.
                write_reserved_record(handle, result)
                try:
                    result = execute(plan, args, output_handle=handle)
                except BaseException as error:
                    result.update(ok=False, execution_state="execution_exception",
                                  device_access=None,
                                  failure=dict(type=type(error).__name__, code=str(error)))
                finally:
                    text = write_reserved_record(handle, result)
        else:
            result = plan
            text = json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False) + "\n"
            if args.output:
                args.output.parent.mkdir(parents=True, exist_ok=True)
                args.output.write_text(text, encoding="utf-8")
        print(text, end="")
        return 0 if result.get("ok", not args.execute) else 1
    except (ValueError, OSError, json.JSONDecodeError) as error:
        p.error(str(error))


if __name__ == "__main__":
    raise SystemExit(main())
