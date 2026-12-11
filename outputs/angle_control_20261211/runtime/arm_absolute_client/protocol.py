"""Strict validation for safety relevant board replies; no hardware access."""

from __future__ import annotations

import json
import math
import hashlib
from dataclasses import dataclass
from typing import Any

PROTOCOL = "arm-rebuild/1"
IDS = (11, 12, 13, 14, 15, 1)
HOME = (2040, 2040, 2049, 2140, 2567, 2514)
SAVED_AT = "2026-12-03T16:29:44+08:00"
HOME_HASH = hashlib.sha256(json.dumps({"ids": list(IDS), "home": list(HOME), "saved_at": SAVED_AT}, separators=(",", ":"), ensure_ascii=False).encode("utf-8")).hexdigest()
AXES = ("base", "shoulder", "elbow", "wrist", "gripper")
STATES = {"waiting_power", "checking", "homing", "ready", "manual", "stopping", "fault", "cancelled"}
REQUIRED_CAPABILITIES = {"saved_absolute_home", "six_servo_sync", "paired_shoulder", "full_endpoint_press", "single_hold_stop",
                         "explicit_recovery", "persistent_power_cycle_guard", "read_only_eeprom", "feedback_completion", "fault_events"}
PROFILE_LIMITS = ((0, 4095), (949, 3071), (1023, 3151), (512, 3097), (700, 3396), (2047, 3150))
CONFIRMATIONS = {"confirm": True, "workspace_clear": True, "physical_stop_ready": True}
SESSION_OPERATIONS = {"move_axis", "begin", "recover", "home", "press", "move_pose", "probe_axis", "heartbeat", "release", "stop", "end", "cancel", "visual_begin", "visual_update", "visual_finish"}


class ProtocolError(RuntimeError):
    """A reply cannot safely be trusted."""


class BoardRejected(RuntimeError):
    def __init__(self, reason: str, status: dict[str, Any]):
        super().__init__(reason)
        self.status = status


def number(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def integer(value: Any) -> bool:
    return isinstance(value, int) and not isinstance(value, bool)


def boot_fingerprint(status: dict[str, Any]) -> str:
    identity = status.get("session_id")
    if not isinstance(identity, str) or len(identity) < 16:
        raise ProtocolError("Missing board boot identity")
    return hashlib.sha256(identity[:16].encode()).hexdigest()[:16]


def validate_home_identity(value):
    if (not isinstance(value,dict) or set(value)!={'ids','home','saved_at','home_hash'}
            or value['ids']!=list(IDS) or not isinstance(value['home'],list) or len(value['home'])!=6
            or any(not integer(p) or not 0<=p<=4095 for p in value['home'])
            or not isinstance(value['saved_at'],str) or not value['saved_at']):
        raise ProtocolError('Invalid saved home identity')
    canonical={key:value[key] for key in ('ids','home','saved_at')}
    checksum=hashlib.sha256(json.dumps(canonical,separators=(',',':'),ensure_ascii=False).encode()).hexdigest()
    if value['home_hash']!=checksum:raise ProtocolError('Saved home identity checksum mismatch')
    return {**canonical,'home_hash':checksum}


def active_home_identity():
    return {'ids':list(IDS),'home':list(HOME),'saved_at':SAVED_AT,'home_hash':HOME_HASH}


def validate_board_compensation(value):
    if not isinstance(value, dict):
        raise ProtocolError("Missing board compensation status")
    if (not isinstance(value.get("table_id"), str) or not value["table_id"]
            or value["table_id"].startswith("pending")
            or not isinstance(value.get("table_hash"), str)
            or len(value["table_hash"]) != 64
            or any(c not in "0123456789abcdef" for c in value["table_hash"])):
        raise ProtocolError("Invalid board compensation table identity")
    if value.get("source_mode") not in {"none", "board_auto", "board_verified_legacy", "home_exempt", "visual_exempt",
                                    "multi_axis_exempt", "press_exempt", "probe_exempt", "home_auto", "home_unmatched"}:
        raise ProtocolError("Invalid board compensation source")
    mask = value.get("requested_mask")
    if not integer(mask) or not 0 <= mask <= 63:
        raise ProtocolError("Invalid board compensation requested mask")
    for name in ("applied_offsets", "requested_targets", "command_targets"):
        vector = value.get(name)
        if not isinstance(vector, list) or len(vector) != 6 or any(not integer(v) for v in vector):
            raise ProtocolError("Invalid board compensation vector: " + name)
    if any(not -32 <= v <= 32 for v in value["applied_offsets"]):
        raise ProtocolError("Invalid board compensation offset range")
    if any(not 0 <= v <= 4095 for name in ("requested_targets", "command_targets") for v in value[name]):
        raise ProtocolError("Invalid board compensation target range")
    rules = value.get("matched_rule_ids")
    if (not isinstance(rules, list) or len(rules) != 6
            or any(v is not None and (not isinstance(v, str) or not v) for v in rules)):
        raise ProtocolError("Invalid board compensation matched IDs")
    for i in range(6):
        if value["command_targets"][i] != value["requested_targets"][i] + value["applied_offsets"][i]:
            raise ProtocolError("Board command target differs from requested target plus offset")
        if value["applied_offsets"][i] and rules[i] is None:
            raise ProtocolError("Board offset lacks a matched rule")
    if value["source_mode"] == "home_auto" and (any(v is None for v in rules) or len(set(rules)) != 1):
        raise ProtocolError("HOME compensation requires one matched six-servo rule")
    selected = any(v is not None for v in rules)
    if selected != (value["source_mode"] in {"board_auto", "board_verified_legacy", "home_auto"}):
        raise ProtocolError("Board compensation source disagrees with matched rules")
    return value


def validate_status(status: Any, *, expected_home_identity=None) -> dict[str, Any]:
    if not isinstance(status, dict):
        raise ProtocolError("Board status must be an object")
    required = {
        "protocol", "firmware", "board", "state", "phase", "powered", "supply_mv",
        "stationary", "reached", "torque_on", "lease", "recoverable", "reason",
        "saved_at", "home", "home_hash", "ids", "positions", "speeds", "moving",
        "torques", "limits", "samples", "fault", "target_writes", "hold_writes",
        "startup_attempts", "capabilities", "profile_verified",
        "feedback_valid", "feedback_age_ms",
    }
    missing = sorted(required - status.keys())
    if missing:
        raise ProtocolError("Missing safety fields: " + ", ".join(missing))
    if status["protocol"] != PROTOCOL:
        raise ProtocolError("Incompatible protocol: " + str(status["protocol"]))
    expected=active_home_identity() if expected_home_identity is None else validate_home_identity(expected_home_identity)
    if any(status[key]!=expected[key] for key in ('ids','home','saved_at','home_hash')):
        raise ProtocolError("Board saved home differs from the explicitly bound specification")
    if status["state"] not in STATES:
        raise ProtocolError("Unknown board state")
    for name in ("powered", "stationary", "reached", "torque_on", "lease", "recoverable", "profile_verified", "feedback_valid"):
        if type(status[name]) is not bool:
            raise ProtocolError(f"Invalid boolean safety field: {name}")
    for name in ("firmware", "board", "phase", "saved_at", "home_hash"):
        if not isinstance(status[name], str) or not status[name]:
            raise ProtocolError(f"Invalid text field: {name}")
    if status["reason"] is not None and not isinstance(status["reason"], str):
        raise ProtocolError("Invalid reason")
    if not number(status["supply_mv"]) or status["supply_mv"] < 0:
        raise ProtocolError("Invalid supply voltage")
    for name in ("positions", "speeds", "moving", "torques", "limits", "samples"):
        values = status[name]
        if not isinstance(values, list) or len(values) != 6:
            raise ProtocolError(f"Invalid six-servo field: {name}")
    for index in range(6):
        if not integer(status["positions"][index]) or not number(status["speeds"][index]):
            raise ProtocolError("Invalid real position/speed feedback")
        if type(status["moving"][index]) not in (bool, int) or status["moving"][index] not in (0, 1):
            raise ProtocolError("Invalid moving feedback")
        if type(status["torques"][index]) not in (bool, int) or status["torques"][index] not in (0, 1):
            raise ProtocolError("Invalid torque feedback")
        limits = status["limits"][index]
        if not isinstance(limits, list) or len(limits) != 2 or not all(integer(v) for v in limits):
            raise ProtocolError("Invalid EEPROM/mechanical limits")
        if not 0 <= limits[0] <= limits[1] <= 4095:
            raise ProtocolError("Unsafe or inverted limits")
        if not isinstance(status["samples"][index], dict):
            raise ProtocolError("Invalid raw feedback sample")
    if status["fault"] is not None and not isinstance(status["fault"], dict):
        raise ProtocolError("Invalid immutable fault snapshot")
    if "gripper_contact_pending" in status and type(status["gripper_contact_pending"]) is not bool:
        raise ProtocolError("Invalid gripper contact state")
    if 'visual' in status:
        visual=status['visual']
        if not isinstance(visual,dict) or type(visual.get('active')) is not bool:
            raise ProtocolError('Invalid visual mode status')
        if visual['active']:
            for value in (status.get('board_time_ms'),status.get('feedback_number'),visual.get('frame_seq')):
                if not integer(value) or not 0<=value<=0xFFFFFFFF:
                    raise ProtocolError('Invalid visual timing or frame counter')
            if type(visual.get('goal_pending')) is not bool:
                raise ProtocolError('Invalid visual target acceptance flag')
    if not isinstance(status["capabilities"], (list, dict)):
        raise ProtocolError("Missing firmware capabilities")
    if any(not isinstance(item, str) for item in status["capabilities"]):
        raise ProtocolError("Malformed firmware capability names")
    if isinstance(status["capabilities"], dict) and any(type(value) is not bool for value in status["capabilities"].values()):
        raise ProtocolError("Malformed firmware capability flags")
    if "board_measured_compensation" in supported_capabilities(status):
        validate_board_compensation(status.get("board_compensation"))
    if "board_measured_home_compensation" in supported_capabilities(status):
        b = validate_board_compensation(status.get("board_compensation"))
        if (not isinstance(b.get("home_table_id"), str) or not b["home_table_id"]
                or b["home_table_id"].startswith("pending")
                or not isinstance(b.get("home_table_hash"), str)
                or len(b["home_table_hash"]) != 64
                or any(c not in "0123456789abcdef" for c in b["home_table_hash"])):
            raise ProtocolError("Invalid independent HOME compensation table identity")
    if "fault_events" in supported_capabilities(status):
        event_id = status.get("fault_event_id")
        if not integer(event_id) or not 0 <= event_id <= 0xFFFFFFFF:
            raise ProtocolError("Invalid fault event identity")
    for name in ("target_writes", "hold_writes", "startup_attempts"):
        if not integer(status[name]) or status[name] < 0:
            raise ProtocolError(f"Invalid counter: {name}")
    if not integer(status["feedback_age_ms"]) or not 0 <= status["feedback_age_ms"] <= 0xFFFFFFFF:
        raise ProtocolError("Invalid feedback sample age")
    return status


def supported_capabilities(status: dict[str, Any]) -> set[str]:
    values = status["capabilities"]
    return set(values) if isinstance(values, list) else {key for key, value in values.items() if value is True}


def control_blockers(status: dict[str, Any]) -> list[str]:
    blockers = []
    if not isinstance(status.get("session_id"), str) or not status["session_id"]:
        blockers.append("当前握手未建立独立会话标识")
    if not status["feedback_valid"] or status["feedback_age_ms"] > 250:
        blockers.append("真实反馈缺失或已经过期")
    supported = supported_capabilities(status)
    if REQUIRED_CAPABILITIES - supported:
        blockers.append("固件缺少本版本要求的安全能力，请升级主板固件")
    if not status["profile_verified"]:
        blockers.append("腕部/夹爪机械范围尚未确认")
    if not status["powered"]:
        blockers.append("机械臂电源未就绪")
    if status["board"].lower().replace("_", "-").replace(" ", "-") not in {"roarm-m2", "waveshare-roarm-m2"}:
        blockers.append("控制板身份不匹配")
    if not status["torque_on"] or not all(status["torques"]):
        blockers.append("真实扭矩反馈未全部开启")
    if not status["stationary"] or any(status["moving"]):
        blockers.append("尚未确认连续真实反馈停稳")
    if any(not lo <= pos <= hi for pos, (lo, hi) in zip(status["positions"], status["limits"])):
        blockers.append("实际位置越过有效绝对范围")
    if any(lo < allowed[0] or hi > allowed[1] for (lo, hi), allowed in zip(status["limits"], PROFILE_LIMITS)):
        blockers.append("板端限位超出本项目的暂定合法范围")
    if status["state"] in {"waiting_power", "checking", "homing", "stopping"}:
        blockers.append("当前状态不允许接管")
    if status["state"] == "fault" and not status["recoverable"]:
        blockers.append("故障不可由软件恢复")
    return blockers


def encode_command(seq: int, op: str, fields: dict[str, Any]) -> bytes:
    payload = {"seq": seq, "op": op, **fields}
    data = (json.dumps(payload, separators=(",", ":"), ensure_ascii=True, allow_nan=False) + "\n").encode("utf-8")
    if len(data) > 1024:
        raise ProtocolError("Command exceeds the 1024 byte protocol limit")
    return data


def decode_envelope(data: bytes, expected_seq: int) -> dict[str, Any]:
    try:
        reply = json.loads(data.decode("utf-8"), parse_constant=lambda x: (_ for _ in ()).throw(ValueError(x)))
    except (UnicodeError, ValueError) as exc:
        raise ProtocolError("Invalid UTF-8 JSON reply") from exc
    if not isinstance(reply, dict) or type(reply.get("seq")) is not int or reply["seq"] != expected_seq:
        raise ProtocolError("Out-of-order or mismatched reply sequence")
    if type(reply.get("ok")) is not bool or "error" not in reply:
        raise ProtocolError("Invalid acknowledgement")
    return reply


def decode_fault_event(data: bytes, expected_seq: int, expected_event: int) -> dict[str, Any]:
    reply = decode_envelope(data, expected_seq)
    if not integer(reply.get("event_id")) or reply["event_id"] != expected_event:
        raise ProtocolError("Mismatched fault event identity")
    if not reply["ok"]:
        raise ProtocolError("Fault evidence unavailable: " + str(reply["error"]))
    item = reply.get("evidence")
    if not isinstance(item, dict) or not isinstance(item.get("reason"), str) or not item["reason"]:
        raise ProtocolError("Missing captured fault evidence")
    index = item.get("axis_index")
    if not integer(index) or not -1 <= index < 6 or item.get("id") != (IDS[index] if index >= 0 else None):
        raise ProtocolError("Inconsistent captured fault servo")
    if not integer(item.get("at_ms")) or type(item.get("recoverable_at_capture")) is not bool:
        raise ProtocolError("Invalid captured fault metadata")
    if not number(item.get("supply_mv")):
        raise ProtocolError("Invalid captured supply")
    for name in ("initial", "target", "positions"):
        values = item.get(name)
        if not isinstance(values, list) or len(values) != 6 or not all(integer(v) for v in values):
            raise ProtocolError("Incomplete captured fault positions")
    samples = item.get("samples")
    if not isinstance(samples, list) or len(samples) != 6:
        raise ProtocolError("Incomplete captured fault feedback")
    for id_, sample in zip(IDS, samples):
        if not isinstance(sample, dict) or sample.get("id") != id_ or type(sample.get("valid")) is not bool:
            raise ProtocolError("Mismatched captured feedback servo")
        raw = sample.get("raw")
        if not isinstance(raw, list) or len(raw) != 15 or not all(integer(v) and 0 <= v <= 255 for v in raw):
            raise ProtocolError("Incomplete captured raw feedback")
    return reply


def decode_reply(data: bytes, expected_seq: int, *, expected_home_identity=None) -> dict[str, Any]:
    reply = decode_envelope(data, expected_seq)
    status = validate_status(reply.get("status"),expected_home_identity=expected_home_identity)
    if not reply["ok"]:
        raise BoardRejected(str(reply["error"] or "Board rejected command"), status)
    return status


VISUAL_DYNAMIC_FIELDS = {
    'state','phase','motion_kind','powered','supply_mv','stationary','reached','torque_on','lease','recoverable',
    'reason','feedback_valid','feedback_age_ms','profile_verified','fault_active','fault_event_id',
    'gripper_contact_pending','target_writes','hold_writes','startup_attempts','positions','speeds','moving',
    'torques','limits','samples','samples_format','session_id','board_time_ms','feedback_number','visual',
}


def decode_visual_reply(data, expected_seq, baseline, *, compact_requested=False):
    envelope=decode_envelope(data,expected_seq)
    if 'status_delta' not in envelope:
        return decode_reply(data,expected_seq)
    delta=envelope['status_delta']
    if (not compact_requested or not envelope['ok'] or not isinstance(baseline,dict)
            or not isinstance(delta,dict) or set(delta)!=VISUAL_DYNAMIC_FIELDS
            or delta['session_id']!=baseline.get('session_id')
            or delta['fault_active'] is not False
            or delta['fault_event_id']!=baseline.get('fault_event_id')
            or not isinstance(delta['visual'],dict) or delta['visual'].get('active') is not True):
        raise ProtocolError('Invalid or unbound visual status delta')
    import copy
    result=copy.deepcopy(baseline)
    # These values are current wire data, never filled from a previous sample.
    result.update(delta)
    return validate_status(result)


def decode_safety(data: bytes, expected_seq: int) -> dict[str, Any]:
    reply = decode_envelope(data, expected_seq)
    if not reply["ok"]:
        raise ProtocolError("Safety diagnostics unavailable; upgrade firmware: " + str(reply["error"]))
    features = reply.get("features")
    if not isinstance(features, list) or not all(isinstance(v, str) for v in features):
        raise ProtocolError("Missing safety diagnostic capabilities")
    if not {"gripper_contact_guard", "manufacturer_servo_protection_only"} <= set(features):
        raise ProtocolError("Firmware does not provide the required manufacturer protection contract")
    grip = reply.get("gripper")
    if not isinstance(grip, dict) or grip.get("state") not in {"clear", "contact_pending"}:
        raise ProtocolError("Invalid gripper contact state")
    if "gripper_force_diagnostics" in features:
        force = reply.get("grip_force")
        if not isinstance(force, dict) or force.get("state") != "unverified" or force.get("enabled") is not False:
            raise ProtocolError("Unsupported grip force control claims")
        if type(force.get("id")) is not int or force["id"] != 1 or force.get("units") != "raw_register":
            raise ProtocolError("Invalid grip force identity or units")
        if type(force.get("evidence_valid")) is not bool or not integer(force.get("at_ms")) or not 0 <= force["at_ms"] <= 0xFFFFFFFF:
            raise ProtocolError("Invalid grip force evidence metadata")
        fields = ("model", "firmware_bytes", "runtime_torque_limit", "runtime_torque_limit_raw")
        if not force["evidence_valid"]:
            if force.get("reason") != "feedback_unavailable" or any(key not in force or force[key] is not None for key in fields):
                raise ProtocolError("Unavailable grip evidence must not expose register values")
        else:
            if force.get("reason") != "runtime_limit_effect_unverified":
                raise ProtocolError("Unverified grip limit effect must remain explicit")
            for key in ("model", "runtime_torque_limit"):
                if not integer(force.get(key)) or not 0 <= force[key] <= 65535:
                    raise ProtocolError("Invalid grip force register word")
            for key, size in (("firmware_bytes", 3), ("runtime_torque_limit_raw", 2)):
                values = force.get(key)
                if not isinstance(values, list) or len(values) != size or any(not integer(v) or not 0 <= v <= 255 for v in values):
                    raise ProtocolError("Invalid grip force raw bytes")
            low, high = force["runtime_torque_limit_raw"]
            if force["runtime_torque_limit"] != low | (high << 8):
                raise ProtocolError("Inconsistent grip force register evidence")
    return reply
