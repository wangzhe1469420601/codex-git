"""Offline camera-space audit. No SDK, serial transport or motion commands."""
import argparse
import csv
import hashlib
import json
from itertools import combinations
from pathlib import Path

import cv2
import numpy as np


def candidates(path):
    rows = []
    for line in path.read_text(encoding="utf8").splitlines():
        cells = line.strip().strip("|").split("|")
        if len(cells) == 6 and cells[0].isdigit():
            rows.append(dict(id=cells[0], role=cells[1],
                             xyz_mm=[float(x) for x in cells[2].split(",")],
                             angles_deg=[float(x) for x in cells[3].split(",")],
                             prior_margin=int(cells[5])))
    if len(rows) != 26 or len({x["id"] for x in rows}) != 26:
        raise ValueError("Expected 26 unique candidates")
    return rows


def pose(row):
    axis = np.array([0., .982, .189])
    axis /= np.linalg.norm(axis)
    a, b = np.radians(row["angles_deg"])
    R = cv2.Rodrigues(axis*a)[0] @ cv2.Rodrigues(np.array([b, 0., 0.]))[0]
    center = np.array(row["xyz_mm"], float)
    return R, center - R @ np.array([87.5, 62.5, 0.])


def project(points, R, t, K, D):
    return cv2.projectPoints(np.asarray(points, float), cv2.Rodrigues(R)[0], t, K, D)[0].reshape(-1, 2)


def screen(row, K, D):
    R, t = pose(row)
    edge = []
    for x in np.linspace(0, 175, 176):
        edge.extend(((x, 0, 0), (x, 125, 0)))
    for y in np.linspace(0, 125, 126):
        edge.extend(((0, y, 0), (175, y, 0)))
    uv = project(edge, R, t, K, D)
    zmin = float(np.min(np.array(edge) @ R[2] + t[2]))
    margin = float(np.min(np.c_[uv[:, 0], uv[:, 1], 1279-uv[:, 0], 719-uv[:, 1]]))
    grid = [(x, y, 0) for y in range(25, 125, 25) for x in range(25, 175, 25)]
    corners = project(grid, R, t, K, D)
    dists = np.linalg.norm(corners[:, None] - corners[None, :], axis=2)
    np.fill_diagonal(dists, np.inf)
    spacing = float(np.min(dists))
    area = float(abs(cv2.contourArea(cv2.convexHull(uv.astype(np.float32)))))
    usable = zmin > 0 and margin >= 40 and spacing >= 12
    return dict(id=row["id"], role=row["role"], min_depth_mm=zmin,
                margin_px=margin, min_corner_spacing_px=spacing, footprint_px2=area,
                tilt_deg=float(np.degrees(np.arccos(np.clip(R[2, 2], -1, 1)))),
                prior_margin_match=int(np.floor(margin)) == row["prior_margin"],
                image_status="usable" if usable else "replace",
                occlusion_status="pending_unregistered_scene",
                cad_status="pending_missing_mount_and_extrinsic",
                final_status="pending" if usable else "replace")


def near_pairs(rows):
    pairs = []
    for left, right in combinations(rows, 2):
        R, _ = pose(left)
        S, _ = pose(right)
        distance = float(np.linalg.norm(np.array(left["xyz_mm"])-right["xyz_mm"]))
        angle = float(np.degrees(np.linalg.norm(cv2.Rodrigues(R.T @ S)[0])))
        if distance < 15 and angle < 5:
            pairs.append(dict(left=left["id"], right=right["id"], distance_mm=distance, angle_deg=angle))
    return pairs


def cad_check(row, model, base_from_camera_mm=None, gripper_from_board_mm=None):
    """Conditional exact IK using B's nominal model, with no transport."""
    if base_from_camera_mm is None or gripper_from_board_mm is None:
        return dict(status="pending", reason="missing_mount_and_extrinsic")
    transforms = [np.asarray(v, float) for v in (base_from_camera_mm, gripper_from_board_mm)]
    for T in transforms:
        if (T.shape != (4, 4) or not np.isfinite(T).all()
                or not np.allclose(T[3], [0, 0, 0, 1])
                or not np.allclose(T[:3, :3].T @ T[:3, :3], np.eye(3))
                or not np.isclose(np.linalg.det(T[:3, :3]), 1)):
            raise ValueError("Expected proper rigid transforms in mm")
    R, t = pose(row)
    cam_from_board = np.eye(4)
    cam_from_board[:3, :3], cam_from_board[:3, 3] = R, t
    B_G = transforms[0] @ cam_from_board @ np.linalg.inv(transforms[1])
    # B's IK consumes the fixed TCP position and G/TCP orientation, not board centre.
    tcp = B_G[:3, 3] + B_G[:3, :3] @ np.array([108.53574445850342, 0., -10.207566461047406])
    try:
        result = model.inverse_geometric(tcp.tolist(), [0.]*4, rotation=B_G[:3, :3].tolist())
    except ValueError as exc:
        return dict(status="rejected_under_assumptions", reason=str(exc))
    return dict(status="nominal_endpoint_only", joint_deltas_deg=result["joint_deltas_deg"],
                collision_verified=False, path_verified=False)


def run(sampling, camera):
    rows = candidates(sampling)
    cam = json.loads(camera.read_text(encoding="utf8"))
    intr = cam["color"]["intrinsics"]
    K = np.array([[intr["fx"], 0, intr["cx"]], [0, intr["fy"], intr["cy"]], [0, 0, 1]])
    D = np.array([cam["color"]["distortion"][k] for k in ("k1", "k2", "p1", "p2", "k3", "k4", "k5", "k6")])
    scores = [screen(row, K, D) for row in rows]
    fit = [pose(row)[0] for row in rows if row["role"] == "拟合"]
    logs = np.array([cv2.Rodrigues(a @ b.T)[0].ravel() for a, b in combinations(fit, 2)])
    sv = np.linalg.svd(logs, compute_uv=False)
    return dict(status="offline_camera_geometry_only", camera_sha256=hashlib.sha256(camera.read_bytes()).hexdigest(),
                sampling_sha256=hashlib.sha256(sampling.read_bytes()).hexdigest(),
                units="mm_deg_px", device_access=False, extrinsic=None,
                max_relative_deg=float(np.degrees(np.linalg.norm(logs, axis=1).max())),
                secondary_ratio=float(sv[1]/sv[0]),
                secondary_rms_deg=float(np.degrees(sv[1]/np.sqrt(len(logs)))),
                rows=scores, near_pairs=near_pairs(rows))


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--sampling", type=Path, required=True)
    p.add_argument("--camera", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    args = p.parse_args()
    result = run(args.sampling, args.camera)
    with args.output.open("x", encoding="utf8", newline="\n") as out:
        json.dump(result, out, indent=2, allow_nan=False)
    with args.output.with_suffix(".csv").open("x", encoding="utf-8-sig", newline="") as out:
        writer = csv.DictWriter(out, fieldnames=list(result["rows"][0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(result["rows"])
