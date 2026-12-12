"""Encoder-angle configuration. Angles are not DH joint angles or gripper mm."""
from __future__ import annotations

import copy
import json
import math
import os
from pathlib import Path
import tempfile

AXES = ("base", "shoulder", "elbow", "wrist", "gripper")
SERVO_IDS = (11, 12, 13, 14, 15, 1)
HOME_TICKS = (2040, 2040, 2049, 2140, 2567, 2514)
AXIS_INDEX = {"base": 0, "shoulder": 1, "elbow": 3, "wrist": 4, "gripper": 5}
PROFILE_LIMITS = ((0, 4095), (949, 3071), (1023, 3151), (512, 3097), (700, 3396), (2047, 3150))
TICKS_PER_REVOLUTION = 4096
TICKS_PER_DEGREE = TICKS_PER_REVOLUTION / 360.0
HOME_HASH = "636754105121faf1c892be1582907b2a5916fdef77d53ed8b554bb1dbf5cbb5b"
DEFAULT_IDENTITY = {
    "firmware": "2.0.0-rc.9-dev.9",
    "home_hash": HOME_HASH,
    "ordinary_table_id": "all-axis-self-weight-20261210-v1",
    "ordinary_table_hash": "f017097f8bc50e331c7140f6d992b4b1f2eb324bdbbcb73ce34e4a0214332e05",
    "home_table_id": "home-self-weight-20261210-v2",
    "home_table_hash": "fedc2427c537564b3628e76baeb49c36120a19031cdd014b6226d19bf0a384d1",
}
TOOL_RUNTIME = "tool-trajectory-dev14"
TOOL_IDENTITY = {
    **DEFAULT_IDENTITY,
    "firmware": "2.0.0-rc.9-dev.14",
    "home_table_id": "disabled-static-home-dev13",
    "home_table_hash": "5b160104459471982f9ac6446a7ed17fd4aa470bb435e1552790fd67e7e1fcd3",
}


class ConfigError(ValueError):
    """Invalid input, pose or configuration; nothing has been commanded."""


def _number(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ConfigError(f"{name} must be a finite number, not bool")
    return float(value)


def _integer(value, name, low, high):
    if isinstance(value, bool) or not isinstance(value, int) or not low <= value <= high:
        raise ConfigError(f"{name} must be an integer in {low}..{high}")
    return value


def validate_acceleration(acceleration_raw):
    """Servo acceleration register units; there is no degree/s^2 conversion."""
    return _integer(acceleration_raw, "acceleration_raw", 1, 20)


def _axis_index(axis):
    if axis not in AXIS_INDEX:
        raise ConfigError(f"Unknown axis: {axis!r}")
    return AXIS_INDEX[axis]


def _logical_tick_limits(limits, axis):
    index = _axis_index(axis)
    low, high = limits[index]
    if axis == "shoulder":
        low = max(low, 4096 - limits[2][1])
        high = min(high, 4096 - limits[2][0])
    if low > high:
        raise ConfigError("Shoulder profile intersection is empty")
    return low, high


def _degrees(tick, axis):
    return (tick - HOME_TICKS[_axis_index(axis)]) / TICKS_PER_DEGREE


def default_config():
    """Return independent defaults. Connecting does not command HOME."""
    axes = {}
    for axis in AXES:
        low, high = _logical_tick_limits(PROFILE_LIMITS, axis)
        axes[axis] = {"min_deg": _degrees(low, axis), "max_deg": _degrees(high, axis)}
    return {
        "schema": "arm-angle-control/1",
        "identity": copy.deepcopy(DEFAULT_IDENTITY),
        "servo_limits": [list(pair) for pair in PROFILE_LIMITS],
        "axes": axes,
        "motion": {"speed_deg_s": 40 / TICKS_PER_DEGREE, "acceleration_raw": 2},
        "safe_pose": {
            "type": "board_home", "targets_ticks": list(HOME_TICKS),
            "speed_ticks_s": 40, "acceleration_raw": 2,
        },
    }


def _speed_ticks(speed_deg_s):
    value = _number(speed_deg_s, "speed_deg_s")
    raw = value * TICKS_PER_DEGREE
    if not 1 <= raw <= 200:
        raise ConfigError("speed_deg_s must map to 1..200 ticks/s before rounding")
    return int(round(raw))


def _validate_safe_pose(config, safe):
    if not isinstance(safe, dict) or safe.get("type") not in ("board_home", "custom"):
        raise ConfigError("safe_pose.type must be board_home or custom")
    targets = safe.get("targets_ticks")
    if not isinstance(targets, (list, tuple)) or len(targets) != 6:
        raise ConfigError("safe_pose.targets_ticks must contain six integer ticks")
    targets = [_integer(value, f"safe_pose.targets_ticks[{i}]", 0, 4095) for i, value in enumerate(targets)]
    speed = _integer(safe.get("speed_ticks_s"), "safe_pose.speed_ticks_s", 1, 200)
    acceleration = validate_acceleration(safe.get("acceleration_raw"))
    for i, (low, high) in enumerate(config["servo_limits"]):
        if not low <= targets[i] <= high:
            raise ConfigError(f"Safe pose servo {SERVO_IDS[i]} outside profile intersection")
    # All logical axes respect configured soft bounds, including saved HOME.
    for axis in AXES:
        angle = _degrees(targets[_axis_index(axis)], axis)
        bounds = config["axes"][axis]
        if not bounds["min_deg"] <= angle <= bounds["max_deg"]:
            raise ConfigError(f"Safe pose {axis} outside configured angle limits")
    if safe["type"] == "board_home":
        if targets != list(HOME_TICKS) or speed != 40 or acceleration != 2:
            raise ConfigError("board_home is saved exact six targets at fixed 40 ticks/s and raw acceleration 2")
    else:
        if speed > 40:
            raise ConfigError("Custom safe reset speed must be in 1..40 ticks/s")
        if targets[1] + targets[2] != 4096:
            raise ConfigError("Custom pose shoulder targets must sum to 4096")
    return {"type": safe["type"], "targets_ticks": targets, "speed_ticks_s": speed, "acceleration_raw": acceleration}


def validate_config(config):
    """Validate and return a detached normalized dictionary; never modifies input."""
    if not isinstance(config, dict) or config.get("schema") != "arm-angle-control/1":
        raise ConfigError("Unsupported angle configuration schema")
    runtime = config.get("runtime_profile", "legacy-dev9")
    if runtime not in ("legacy-dev9", TOOL_RUNTIME):
        raise ConfigError("Unsupported runtime profile")
    identity = TOOL_IDENTITY if runtime == TOOL_RUNTIME else DEFAULT_IDENTITY
    if config.get("identity") != identity:
        raise ConfigError("Configuration firmware/HOME/calibration identity mismatch")
    limits = config.get("servo_limits")
    if not isinstance(limits, (list, tuple)) or len(limits) != 6:
        raise ConfigError("servo_limits must contain six profile intersections")
    normalized_limits = []
    for i, (pair, maximum) in enumerate(zip(limits, PROFILE_LIMITS)):
        if not isinstance(pair, (list, tuple)) or len(pair) != 2:
            raise ConfigError("Each servo limit must be [low, high]")
        low = _integer(pair[0], f"servo_limits[{i}].low", maximum[0], maximum[1])
        high = _integer(pair[1], f"servo_limits[{i}].high", maximum[0], maximum[1])
        if low > high:
            raise ConfigError("Servo limit intersection is empty")
        normalized_limits.append([low, high])
    axes = config.get("axes")
    if not isinstance(axes, dict) or set(axes) != set(AXES):
        raise ConfigError("axes must contain exactly the five logical axes")
    normalized_axes = {}
    for axis in AXES:
        bounds = axes[axis]
        if not isinstance(bounds, dict):
            raise ConfigError(f"{axis} limits must be an object")
        low = _number(bounds.get("min_deg"), f"{axis}.min_deg")
        high = _number(bounds.get("max_deg"), f"{axis}.max_deg")
        tick_low, tick_high = _logical_tick_limits(normalized_limits, axis)
        if low > high or low < _degrees(tick_low, axis) or high > _degrees(tick_high, axis):
            raise ConfigError(f"{axis} angle limits may narrow but never widen the servo intersection")
        normalized_axes[axis] = {"min_deg": low, "max_deg": high}
    motion = config.get("motion")
    if not isinstance(motion, dict):
        raise ConfigError("motion must be an object")
    speed = _number(motion.get("speed_deg_s"), "motion.speed_deg_s")
    _speed_ticks(speed)
    acceleration = validate_acceleration(motion.get("acceleration_raw"))
    result = {
        "schema": "arm-angle-control/1", "identity": copy.deepcopy(identity),
        "servo_limits": normalized_limits, "axes": normalized_axes,
        "motion": {"speed_deg_s": speed, "acceleration_raw": acceleration},
    }
    result["safe_pose"] = _validate_safe_pose(result, config.get("safe_pose"))
    if runtime == TOOL_RUNTIME:
        result["runtime_profile"] = runtime
        mapping = config.get("encoder_mapping")
        if mapping is not None and not isinstance(mapping, dict):
            raise ConfigError("encoder_mapping must be a measured mapping record or null")
        result["encoder_mapping"] = copy.deepcopy(mapping)
    return result


def load_config(path):
    with Path(path).open("r", encoding="utf-8") as stream:
        return validate_config(json.load(stream))


def save_config(path, config):
    """Validate first, then fsync and atomically replace a file in the same directory."""
    validated = validate_config(config)
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    temporary = None
    try:
        with tempfile.NamedTemporaryFile("w", encoding="utf-8", dir=target.parent, prefix=f".{target.name}.", suffix=".tmp", delete=False) as stream:
            temporary = Path(stream.name)
            json.dump(validated, stream, ensure_ascii=False, indent=2, allow_nan=False)
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, target)
    finally:
        if temporary is not None and temporary.exists():
            temporary.unlink()
    return validated


def _angle_to_tick(config, axis, angle):
    index = _axis_index(axis)
    angle = _number(angle, f"{axis} angle")
    limits = config["axes"][axis]
    if not limits["min_deg"] <= angle <= limits["max_deg"]:
        raise ConfigError(f"{axis} angle outside soft limits before rounding")
    tick_low, tick_high = _logical_tick_limits(config["servo_limits"], axis)
    if not _degrees(tick_low, axis) <= angle <= _degrees(tick_high, axis):
        raise ConfigError(f"{axis} angle outside servo intersection before rounding")
    tick = int(round(HOME_TICKS[index] + angle * TICKS_PER_DEGREE))
    if not tick_low <= tick <= tick_high:
        raise ConfigError(f"{axis} rounded target outside servo intersection")
    return tick


def angle_to_tick(config, axis, angle):
    return _angle_to_tick(validate_config(config), axis, angle)


def tick_to_angle(config, axis, tick):
    config = validate_config(config)
    tick = _integer(tick, f"{axis} tick", 0, 4095)
    low, high = _logical_tick_limits(config["servo_limits"], axis)
    if not low <= tick <= high:
        raise ConfigError(f"{axis} tick outside servo intersection")
    return _degrees(tick, axis)


def validate_pose(config, angles):
    config = validate_config(config)
    if not isinstance(angles, dict) or set(angles) != set(AXES):
        raise ConfigError("Pose requires all five logical axis angles exactly once")
    targets = list(HOME_TICKS)
    for axis in AXES:
        targets[AXIS_INDEX[axis]] = _angle_to_tick(config, axis, angles[axis])
    targets[2] = 4096 - targets[1]
    low, high = config["servo_limits"][2]
    if not low <= targets[2] <= high:
        raise ConfigError("Paired shoulder follower outside servo intersection")
    return targets


def validate_safe_pose(config, safe_pose):
    """Validate a supplied reset definition without altering the saved config."""
    return _validate_safe_pose(validate_config(config), safe_pose)


def speed_to_ticks(config, speed):
    validate_config(config)
    return _speed_ticks(speed)
