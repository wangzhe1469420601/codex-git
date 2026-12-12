"""Replay recorded safety feedback through CAD FK; never access hardware.

This diagnostic intentionally cannot certify live controller health or physical
encoder indexing. A safety reply does not contain the complete controller state.
"""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from .geometry import base_ee_tcp_coordinates, validate_transform
from .robot_kinematics import SERVO_IDS, pose_from_ticks


def audit_recording(recording):
    frames, errors = [], []
    for entry in recording["replies"]:
        reply = entry["reply"]
        if reply.get("ok") is not True:
            errors.append({"operation": entry["op"], "error": reply.get("error"),
                           "fault_event_id": reply.get("fault_event_id")})
            continue
        if entry["op"] != "safety":
            continue
        precision = reply["motion_precision"]
        axes = precision["axes"]
        if (entry.get("strict_decode") != "passed"
                or precision.get("feedback_valid") is not True
                or len(axes) != 6 or any(a.get("valid") is not True for a in axes)):
            raise ValueError("Require six valid, strictly decoded feedback axes")
        ids = [a["id"] for a in axes]
        if ids != list(SERVO_IDS):
            raise ValueError("Unexpected servo IDs/order")
        ticks = [a["position"] for a in axes]  # Never goal_register/command_target.
        times = [a["sample_at_ms"] for a in axes]
        if any(type(t) is not int or t < 0 for t in times):
            raise ValueError("Require nonnegative integer sample timestamps")
        pose = pose_from_ticks(ticks, servo_ids=ids)
        point_checks = []
        for point in ([.3, .1, .2], [-.12, .08, .45], [.2, -.3, -.1]):
            result = base_ee_tcp_coordinates(pose["T_base_ee"], pose["T_ee_tcp"], point_base=point)
            point_checks.append({k: v.tolist() if isinstance(v, np.ndarray) else v
                                 for k, v in result.items() if not k.startswith("T_")})
        ee, tcp, offset = (validate_transform(pose[k]) for k in
                           ("T_base_ee", "T_base_tcp", "T_ee_tcp"))
        metrics = {
            "tcp_composition_max_abs": float(np.max(np.abs(ee @ offset - tcp))),
            "inverse_max_abs": float(np.max(np.abs(np.asarray(pose["T_ee_base"]) @ ee - np.eye(4)))),
            "rotation_orthogonality_max_abs": float(np.max(np.abs(ee[:3, :3].T @ ee[:3, :3] - np.eye(3)))),
            "point_roundtrip_max_m": max(c[f"roundtrip_error_{f}"] for c in point_checks for f in ("ee", "tcp")),
        }
        if any(v > 1e-10 for v in metrics.values()):
            raise ValueError("Numerical coordinate-chain consistency failed")
        frames.append({"sample_at_ms": times, "pose": pose,
                       "goal_register_ticks": [a["goal_register"] for a in axes],
                       "point_checks": point_checks, "metrics": metrics})
    if len(frames) < 3:
        raise ValueError("Require at least three recorded safety frames")
    times = np.asarray([f["sample_at_ms"] for f in frames], dtype=np.int64)
    if not np.all(np.diff(times, axis=0) > 0):
        raise ValueError("Per-axis timestamps must advance; repeated/stale feedback rejected")
    ticks = np.asarray([f["pose"]["raw_ticks"] for f in frames])
    return {
        "schema": "handeye-recorded-feedback-audit/1",
        "observation_at": recording["observed_at"],
        "scope": "offline_replay_of_recorded_actual_feedback",
        "device_access": False, "recorded_feedback_to_nominal_pose_passed": True,
        "sample_times_advance_within_recording": True,
        "live_feedback_chain_verified": False, "physical_mapping_verified": False,
        "physical_accuracy_verified": False, "hardware_xyz_ready": False,
        "limitations": ["No new device observation in this replay",
                        "Safety frames do not establish full state, torque, lease or fault cause",
                        "User-selected 45 degree phase and positive direction are nominal",
                        "Encoder timestamps advancing do not establish current wall-clock freshness"],
        "protocol_errors": errors, "frame_count": len(frames),
        "servo_ids": list(SERVO_IDS), "peak_to_peak_ticks": np.ptp(ticks, axis=0).tolist(),
        "max_metrics": {k: max(f["metrics"][k] for f in frames) for k in frames[0]["metrics"]},
        "frames": frames,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    raw = args.recording.read_bytes()
    result = audit_recording(json.loads(raw))
    result["source"] = {"path": str(args.recording.resolve()), "sha256": hashlib.sha256(raw).hexdigest()}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(result, stream, ensure_ascii=True, indent=2, allow_nan=False)
        stream.write("\n")
    print(json.dumps({k: v for k, v in result.items() if k != "frames"}, ensure_ascii=True))


if __name__ == "__main__":
    main()
