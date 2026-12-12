"""Pure NumPy wrist FK. No device, controller, camera or network imports.

T_base_ee maps wrist-frame column vectors into the shoulder-axis model base.
Translations are metres; joint angles are radians. The shipped geometry and
modified wrist axis are provisional. A computed pose is not physical validation.
"""

import hashlib
import json
from pathlib import Path

import numpy as np


SERVO_IDS = (11, 12, 13, 14, 15, 1)
JOINT_INDICES = {"base": 0, "shoulder": 1, "elbow": 3, "wrist": 4}
ALGORITHM = "yaw-planar-shoulder-elbow-pitch-wrist-v1"
DEFAULT_MODEL_PATH = Path(__file__).resolve().parents[1] / "config/robot_kinematics.json"


def _finite_number(value, name):
    if isinstance(value, (bool, np.bool_)) or not isinstance(value, (int, float, np.number)):
        raise ValueError(f"{name} must be a finite real number")
    if np.iscomplexobj(value) or not np.isfinite(value):
        raise ValueError(f"{name} must be a finite real number")
    return float(value)


def _validate_model(model):
    """Check the supported mathematical model, not its physical accuracy."""
    try:
        if model["schema_version"] != 1 or model["algorithm"] != ALGORITHM:
            raise ValueError("Unsupported kinematic model schema or algorithm")
        if model["units"] != "m_rad":
            raise ValueError("Model must use m_rad; no implicit unit conversion is performed")
        if tuple(model["servo_ids"]) != SERVO_IDS:
            raise ValueError("Model servo_ids must be [11, 12, 13, 14, 15, 1]")
        # The source hardware uses a single-turn 4096-count encoder. Other
        # gearing/scales require a new model contract, not silent defaults.
        if model["ticks_per_revolution"] != 4096:
            raise ValueError("This model requires 4096 encoder ticks per revolution")
        for field in ("model_id", "status", "frame_definition", "base_frame", "ee_frame"):
            if not isinstance(model[field], str) or not model[field].strip():
                raise ValueError(f"Model {field} must be a nonempty string")
        g = model["geometry_m"]
        for name in ("upper_a", "upper_b", "forearm_a", "forearm_b"):
            value = _finite_number(g[name], name)
            if name.endswith("_a") and value <= 0:
                raise ValueError(f"{name} must be positive")
        for name in JOINT_INDICES:
            mapping = model["joint_mapping"][name]
            _finite_number(mapping["zero_tick"], f"{name}.zero_tick")
            _finite_number(mapping["offset_rad"], f"{name}.offset_rad")
            if type(mapping["direction"]) is not int or mapping["direction"] not in (-1, 1):
                raise ValueError(f"{name}.direction must be -1 or 1")
        # Also ensures that the entire model can be retained as finite JSON
        # and hashed with the same representation used in pose evidence.
        model_sha256(model)
    except (KeyError, TypeError) as exc:
        raise ValueError(f"Incomplete or malformed kinematic model: {exc}") from exc


def load_model(path=DEFAULT_MODEL_PATH):
    """Read and validate a local JSON model; this is the only file-reading API."""
    model = json.loads(Path(path).read_text(encoding="utf-8"))
    _validate_model(model)
    return model


def model_sha256(model):
    """SHA256 of canonical UTF-8 JSON, including metadata and source hashes.

    Keys are sorted, separators are ',' and ':', ensure_ascii=False,
    allow_nan=False. This is not the pretty-printed model file's byte hash.
    """
    canonical = json.dumps(model, sort_keys=True, separators=(",", ":"),
                           ensure_ascii=False, allow_nan=False).encode("utf-8")
    return hashlib.sha256(canonical).hexdigest()


def _observed_ticks(ticks, servo_ids):
    if servo_ids is not None and tuple(servo_ids) != SERVO_IDS:
        raise ValueError("Observed servo_ids must be [11, 12, 13, 14, 15, 1]")
    if not isinstance(ticks, (list, tuple, np.ndarray)) or len(ticks) != 6:
        raise ValueError("Six observed integer ticks are required, in model servo order")
    if any(isinstance(t, (bool, np.bool_)) or not isinstance(t, (int, np.integer)) for t in ticks):
        raise ValueError("Observed ticks must be integers, not booleans or rounded angles")
    if any(not 0 <= t < 4096 for t in ticks):
        raise ValueError("Observed ticks must be in the single-turn range 0..4095")
    return [int(t) for t in ticks]


def pose_from_ticks(ticks, model, *, servo_ids=None):
    """Return JSON-ready FK and provenance without changing ticks or model.

    Input ticks are measured encoder positions, not targets or HOME-relative
    GUI angles. Order is [11,12,13,14,15,1]; pass servo_ids to check a feedback
    frame's order. Shoulder ID12 drives FK. ID13 remains an independent raw
    observation; pair residual is diagnostic, with no unmeasured pass threshold.

    Output includes T_base_ee (4x4 list), units, raw_ticks, servo_ids,
    joint_angles_rad, pitch_rad, shoulder_pair, fk_model_sha256, model_id,
    model_status, frame_definition, base_frame, ee_frame and fk_verified=False.
    This function cannot certify freshness, rigidity, geometry or real accuracy.
    """
    _validate_model(model)
    raw = _observed_ticks(ticks, servo_ids)
    scale = 2 * np.pi / model["ticks_per_revolution"]
    angles = {}
    for name, index in JOINT_INDICES.items():
        mapping = model["joint_mapping"][name]
        angles[name] = float(mapping["offset_rad"] +
                             (raw[index] - mapping["zero_tick"]) * mapping["direction"] * scale)
    b, s, e, w = (angles[name] for name in JOINT_INDICES)
    g = model["geometry_m"]
    radial = (g["upper_a"] * np.sin(s) + g["upper_b"] * np.cos(s) +
              g["forearm_a"] * np.sin(s+e) + g["forearm_b"] * np.cos(s+e))
    height = (g["upper_a"] * np.cos(s) - g["upper_b"] * np.sin(s) +
              g["forearm_a"] * np.cos(s+e) - g["forearm_b"] * np.sin(s+e))
    pitch = s + e + w - np.pi / 2
    cb, sb, cp, sp = np.cos(b), np.sin(b), np.cos(pitch), np.sin(pitch)
    # Rz(b) @ Ry(pitch). The wrist's +Y is tangential and +X tilts toward
    # base -Z for positive pitch. This reproduces the source tool convention.
    T = np.array([[cb*cp, -sb, cb*sp, radial*cb],
                  [sb*cp, cb, sb*sp, radial*sb],
                  [-sp, 0., cp, height],
                  [0., 0., 0., 1.]], dtype=np.float64)
    return {
        "T_base_ee": T.tolist(),
        "units": "m_rad",
        "raw_ticks": raw,
        "servo_ids": list(SERVO_IDS),
        "joint_angles_rad": angles,
        "pitch_rad": float(pitch),
        "shoulder_pair": {
            "leader_id": 12,
            "follower_id": 13,
            "leader_tick": raw[1],
            "follower_tick": raw[2],
            "nominal_sum_ticks": 4096,
            "sum_residual_ticks": raw[1] + raw[2] - 4096,
            "usage": "diagnostic_only_no_physical_acceptance_threshold",
        },
        "fk_model_sha256": model_sha256(model),
        "model_id": model["model_id"],
        "model_status": model["status"],
        "frame_definition": model["frame_definition"],
        "base_frame": model["base_frame"],
        "ee_frame": model["ee_frame"],
        "fk_verified": False,
    }


def T_base_ee_from_ticks(ticks, model, *, servo_ids=None):
    """Return a float64 (4,4) wrist-to-base transform, in metres/radians.

    A matrix alone carries no physical validation flag; use pose_from_ticks
    when saving evidence. No gripper TCP or opening angle enters the pose.
    """
    return np.asarray(pose_from_ticks(ticks, model, servo_ids=servo_ids)["T_base_ee"],
                      dtype=np.float64)
