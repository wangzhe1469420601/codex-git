"""Confirmed CAD Base/EE=G/TCP geometry, with metre/radian public boundaries.

The vendored CAD evaluator is byte-identical to the frozen source. No device
imports or simulated encoder fallback. Historical wrist FK lives separately in
legacy_robot_kinematics.py and cannot be selected by the current pipeline.
"""
import hashlib
import json
from pathlib import Path

import numpy as np

from .geometry import invert_transform, validate_transform
from .vendor.cad_tcp import CadTcpModel

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_MODEL_PATH = ROOT / "config/robot_cad.json"
SERVO_IDS = (11, 12, 13, 14, 15, 1)
JOINTS = ("base", "shoulder", "elbow", "wrist")


def model_sha256(model):
    data = json.dumps(model, sort_keys=True, separators=(",", ":"),
                      ensure_ascii=False, allow_nan=False).encode("utf-8")
    return hashlib.sha256(data).hexdigest()


def _validate_model(model):
    if (model.get("schema") != "handeye-cad-model/1"
            or model.get("ee_frame") != "G_body"
            or model.get("base_frame") != "B_shoulder_height"
            or model.get("units") != "m_rad"):
        raise ValueError("Require confirmed CAD B/G model; legacy virtual_wrist is historical only")
    profile = model["cad_profile"]
    if model_sha256(profile) != model["profile_canonical_sha256"]:
        raise ValueError("Frozen CAD profile hash mismatch")
    if profile["definition_id"] != model["tcp_definition_id"]:
        raise ValueError("TCP definition differs from frozen CAD profile")
    for key in ("T_G_TCP_fixed", "T_B_TCP_cad_pose"):
        validate_transform(profile[key])


def load_model(path=DEFAULT_MODEL_PATH):
    model = json.loads(Path(path).read_text(encoding="utf-8"))
    if model.get("schema") != "handeye-cad-model/1":
        raise ValueError("Legacy virtual_wrist model is historical only; use config/robot_cad.json")
    for source in model["sources"]:
        raw = (ROOT / source["path"]).read_bytes()
        if hashlib.sha256(raw).hexdigest() != source["sha256"]:
            raise ValueError(f"Frozen source hash mismatch: {source['path']}")
        if source["path"].endswith(".json"):
            model["cad_profile"] = json.loads(raw)
    _validate_model(model)
    return model


def _metres(transform_mm):
    result = validate_transform(transform_mm)
    result[:3, 3] *= .001
    return result


def frame_contract(model=None):
    model = load_model() if model is None else model
    _validate_model(model)
    return {key: model[key] for key in (
        "base_frame", "ee_frame", "tcp_frame", "frame_definition", "tcp_definition_id", "units") } | {
        "T_ee_tcp": _metres(model["cad_profile"]["T_G_TCP_fixed"]).tolist(),
        "fk_model_sha256": model_sha256(model), "model_id": model["model_id"],
    }


def validate_frame_contract(document, model=None):
    """Reject stale frame names, units, model identities and TCP offsets."""
    if not isinstance(document, dict):
        raise ValueError("A provenance-bearing CAD frame document is required, not a bare matrix")
    expected = frame_contract(model)
    for key, value in expected.items():
        if key == "T_ee_tcp":
            actual = validate_transform(document.get(key))
            if not np.allclose(actual, value, atol=1e-12, rtol=0):
                raise ValueError("T_ee_tcp differs from confirmed CAD offset")
        elif document.get(key) != value:
            raise ValueError(f"CAD frame contract mismatch: {key}")
    return expected


def pose_from_joint_angles(joint_angles_rad, model=None, *, gripper_angle_rad=0.):
    """Four right-handed geometric deltas from STEP, in radians; not ticks/HOME.

    Geometry is nominal CAD. Gripper opening is recorded independently and
    never affects Base/EE/TCP transforms. This API grants no physical validity.
    """
    model = load_model() if model is None else model
    _validate_model(model)
    q = np.asarray(joint_angles_rad, dtype=float)
    if q.shape != (4,) or not np.all(np.isfinite(q)):
        raise ValueError("joint_angles_rad must contain four finite geometric angles")
    opening = float(gripper_angle_rad)
    if not np.isfinite(opening):
        raise ValueError("gripper_angle_rad must be finite")
    cad = CadTcpModel(model["cad_profile"]).forward(np.degrees(q).tolist())
    tcp = _metres(cad["T_B_TCP"])
    offset = _metres(model["cad_profile"]["T_G_TCP_fixed"])
    ee = validate_transform(tcp @ invert_transform(offset))
    return {**frame_contract(model),
            "T_base_ee": ee.tolist(), "T_ee_base": invert_transform(ee).tolist(),
            "T_base_tcp": tcp.tolist(), "T_tcp_base": invert_transform(tcp).tolist(),
            "joint_angles_rad": dict(zip(JOINTS, q.tolist())),
            "gripper_angle_rad": opening, "gripper_spatially_decoupled": True,
            "input_kind": "geometric_joint_deltas_from_STEP", "model_status": "cad_nominal",
            "fk_verified": False, "physical_accuracy_verified": False,
            "hardware_xyz_ready": False, "device_access": False,
            "source_records": model["sources"]}


class MissingEncoderMapping(ValueError):
    def __init__(self, model):
        self.missing_fields = list(model["missing_mapping_fields"])
        super().__init__("Actual encoder mapping unavailable: " + ", ".join(self.missing_fields))


def pose_from_ticks(ticks, model=None, *, servo_ids=None):
    """Reject actual feedback until an owner-validated mapping is delivered.

    Changing a JSON flag or injecting a simulation mapping does not implement
    physical commissioning. No pose is emitted on this path in this release.
    """
    model = load_model() if model is None else model
    _validate_model(model)
    if servo_ids is not None and tuple(servo_ids) != SERVO_IDS:
        raise ValueError("Observed servo_ids must be [11, 12, 13, 14, 15, 1]")
    if (not isinstance(ticks, (list, tuple, np.ndarray)) or len(ticks) != 6
            or any(isinstance(t, (bool, np.bool_)) or not isinstance(t, (int, np.integer))
                   or not 0 <= t < 4096 for t in ticks)):
        raise ValueError("Six observed integer single-turn ticks are required")
    raise MissingEncoderMapping(model)


def T_base_ee_from_ticks(ticks, model=None, *, servo_ids=None):
    return np.asarray(pose_from_ticks(ticks, model, servo_ids=servo_ids)["T_base_ee"])
