"""Reproduce the December stationary batch without device access."""
import hashlib
import json
from itertools import combinations
from pathlib import Path
import sys

import cv2
import numpy as np
from methods import compare


def read(path):
    return json.loads(path.read_text(encoding="utf8"))


def pairs(B, C, names):
    rows, axes = [], []
    for i, j in combinations(range(len(B)), 2):
        row = dict(a=names[i], b=names[j])
        for key, poses in (("robot", B), ("board", C)):
            a, b = poses[i], poses[j]
            rv = cv2.Rodrigues(a[:3, :3].T @ b[:3, :3])[0].ravel()
            row[key + "_deg"] = np.degrees(np.linalg.norm(rv))
            row[key + "_mm"] = np.linalg.norm(a[:3, 3] - b[:3, 3]) * 1000
            if key == "robot" and 3 not in (i, j):
                axes.append(cv2.Rodrigues(a[:3, :3] @ b[:3, :3].T)[0].ravel())
        rows.append(row)
    return rows, np.linalg.svd(np.degrees(axes), compute_uv=False).tolist()


def replay(root):
    sys.path.insert(0, str(root))
    from handeye.board import detect, camera_matrix, distortion_vector
    from handeye.validation import evaluate_depth_consistency
    from handeye.acquisition import stable_feedback

    evidence = root / "evidence"
    batch = read(evidence / "analysis-20261212/samples.json")
    names = [s["sample_id"] for s in batch["samples"]]
    if names != [f"sample-{i:03}" for i in (1, 3, 4, 5, 6, 7, 8, 9)]:
        raise ValueError("Unexpected historical split")
    frames, B, C, obj, img, errors, bias = [], [], [], [], [], [], []
    profile = None
    for name, sample in zip(names, batch["samples"]):
        folder = evidence / "calibration-20261212" / name
        record = read(folder / "stationary-sample.json")
        rows, cam = record["robot_rows"], record["camera"]
        ticks = stable_feedback(rows, batch["scope"])
        if ticks != sample["raw_ticks"] or len(cam["frames"]) != 3:
            raise ValueError(name)
        current = [cam[k] for k in ("serial", "color", "aligned_depth", "raw_depth",
                                    "depth_scale_m_per_raw_unit")] + [record["board"]]
        if cam["aligned_to"] != "color" or (profile and current != profile):
            raise ValueError("Camera or board changed")
        profile = current
        intr, dist = cam["color"]["intrinsics"], cam["color"]["distortion"]
        K, D = camera_matrix(intr), distortion_vector(dist)
        for index, frame in enumerate(cam["frames"]):
            path = folder / "camera" / frame["file"]
            t = frame["host_received_monotonic_ns"]
            if not rows[0]["request_end_ns"] <= t <= rows[-1]["request_start_ns"]:
                raise ValueError("Frame outside feedback window")
            if hashlib.sha256(path.read_bytes()).hexdigest() != frame["sha256"]:
                raise ValueError("Frame hash mismatch")
            with np.load(path) as data:
                rgb = data["rgb"]
                d = detect(rgb, record["board"], intr, dist)
                z = evaluate_depth_consistency(d, data["depth_raw"], intr, dist,
                                               depth_scale_m=cam["depth_scale_m_per_raw_unit"])
            uv = np.array(d["image_points_px"])
            mask = np.zeros(rgb.shape[:2], np.uint8)
            cv2.fillConvexPoly(mask, cv2.convexHull(uv.astype(np.int32)), 1)
            lap = cv2.Laplacian(cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY), cv2.CV_64F)
            valid = [x for x in z["point_residuals"] if x["valid"]]
            norms = [x["corner_error_mm"] for x in valid]
            errors.extend(norms)
            bias.extend(x["signed_depth_error_mm"] for x in valid)
            frames.append(dict(sample=name, frame=index, ticks=ticks, feedback=len(rows),
                               nearest_ms=min(abs(r["request_end_ns"]-t) for r in rows)/1e6,
                               skew_us=frame["rgb_depth_skew_us"], sharp=lap[mask > 0].var(),
                               corners=len(uv), px=d["reprojection_error_px"],
                               valid=len(valid), dz=z["depth_bias_mm"],
                               rms=np.sqrt(np.mean(np.square(norms))),
                               missing=[d["corner_ids"][x["index"]] for x in z["point_residuals"]
                                        if not x["valid"]]))
            if index == 1:
                if frame["sha256"] != sample["frame_sha256"]:
                    raise ValueError("FK pairing mismatch")
                B.append(np.array(sample["T_base_ee"]))
                C.append(np.array(d["T_cam_target"]))
                obj.append(np.array(d["object_points_m"]))
                img.append(uv)
    motion, sv = pairs(B, C, names)
    cad = read(evidence / "wrist45-20261212/raw-session-review/samples.json")["samples"]
    for s, a in zip(batch["samples"], cad, strict=True):
        if any(s[k] != a[k] for k in ("sample_id", "raw_ticks", "frame_sha256")):
            raise ValueError("CAD pairing mismatch")
    nominal = [np.asarray(s["T_base_ee"]) for s in cad]
    return dict(opencv=cv2.__version__, frames=frames, pairs=motion, fit_rotation_sv_deg=sv,
                cad45_methods=compare(nominal, C, obj, img, K, D, hold=3),
                valid=len(errors), rms=np.sqrt(np.mean(np.square(errors))), dz=np.mean(bias),
                methods=compare(B, C, obj, img, K, D, hold=3),
                T_base_cam=None, grasp_ready=False, fk_verified=False)


if __name__ == "__main__":
    result = replay(Path(sys.argv[1]).resolve())
    with Path(sys.argv[2]).open("x", encoding="utf8") as out:
        out.write(json.dumps(result, indent=2, allow_nan=False))

