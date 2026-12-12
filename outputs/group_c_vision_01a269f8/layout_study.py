"""Planning-only mounts/cameras and four-DOF screening. No device access."""
import argparse
import csv
import hashlib
import json
from itertools import combinations
from pathlib import Path
import sys

import cv2
import numpy as np

from audit_candidates import candidates, pose, project

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "outputs/angle_control_20261211"))
from app.cad_tool import load_cad_tool_model
from app.cad_tcp import CadTcpModel, rotation_about_line
from app.model import default_config


def transform(R, t):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, t
    return T


def layouts():
    theta = np.arctan2(.189, .982)
    gamma = np.radians(20.)
    camera_R = np.array([[0., np.sin(theta), -np.cos(theta)],
                         [1., 0., 0.], [0., -np.cos(theta), -np.sin(theta)]])
    board_R = np.array([[0., -np.sin(gamma), -np.cos(gamma)],
                        [1., 0., 0.], [0., -np.cos(gamma), np.sin(gamma)]])
    values = []
    for name, centre, camera in [
            ("preferred", [145., 0., 100.], [725., -6.780005, 330.]),
            ("backup", [145., -115., 80.], [745., -121.780005, 350.])]:
        values.append(dict(name=name, status="design_assumption_not_calibration",
                           board_center_G_mm=centre,
                           T_G_tag=transform(board_R, np.array(centre)-board_R @ [87.5, 62.5, 0.]),
                           T_B_cam=transform(camera_R, camera)))
    return values


def board_points():
    corners = np.array([(x, y, 0.) for y in range(25, 125, 25) for x in range(25, 175, 25)])
    boundary = np.array([(x, y, 0.) for x in range(176) for y in (0, 125)]
                        + [(x, y, 0.) for y in range(126) for x in (0, 175)])
    return corners, boundary


def image_check(C_M, K, D):
    corners, boundary = board_points()
    R, t = C_M[:3, :3], C_M[:3, 3]
    zmin = float(np.min(boundary @ R[2] + t[2]))
    if zmin <= 0:
        return dict(status="reject_behind_camera", min_depth_mm=zmin)
    uv = project(boundary, R, t, K, D)
    margin = float(np.min(np.c_[uv[:, 0], uv[:, 1], 1279-uv[:, 0], 719-uv[:, 1]]))
    grid = project(corners, R, t, K, D)
    distance = np.linalg.norm(grid[:, None]-grid[None, :], axis=2)
    np.fill_diagonal(distance, np.inf)
    spacing = float(distance.min())
    centre = R @ [87.5, 62.5, 0.] + t
    front_cos = float(np.dot(R[:, 2], centre)/np.linalg.norm(centre))
    ok = margin >= 40 and spacing >= 12 and front_cos > 0
    return dict(status="pass" if ok else "reject_geometry", min_depth_mm=zmin,
                margin_px=margin, min_corner_spacing_px=spacing, front_cos=front_cos)


def segment_distance(a, b, c, d):
    """Minimum distance between closed 3D segments, including parallel segments."""
    a, b, c, d = [np.asarray(v, float) for v in (a, b, c, d)]
    u, v, w = b-a, d-c, a-c
    uu, vv, uv = u @ u, v @ v, u @ v
    def point_segment(p, x, delta, length):
        t = float(np.clip((p-x) @ delta / length, 0, 1)) if length > 0 else 0.
        return np.linalg.norm(p-x-t*delta)
    distances = [point_segment(a, c, v, vv), point_segment(b, c, v, vv),
                 point_segment(c, a, u, uu), point_segment(d, a, u, uu)]
    denominator = uu*vv-uv*uv
    if denominator > 1e-12*max(uu*vv, 1.):
        s = (uv*(v @ w)-vv*(u @ w))/denominator
        t = (uu*(v @ w)-uv*(u @ w))/denominator
        if 0 <= s <= 1 and 0 <= t <= 1:
            distances.append(np.linalg.norm(w+s*u-t*v))
    return float(min(distances))


def link_segments(q, G, cad):
    prefix = np.eye(4)
    joints = []
    for name, angle in zip(("base", "shoulder", "elbow", "wrist"), q):
        axis = cad.profile["joint_axes_B"][name]
        point = np.asarray(axis["point_mm"])
        joints.append((prefix @ np.r_[point, 1.])[:3])
        prefix = prefix @ np.asarray(rotation_about_line(point, axis["direction"], angle))
    gx = G[:3, :3][:, 0]
    return [("upper_arm", joints[1], joints[2]),
            ("forearm", joints[2], joints[3]),
            ("gripper_proxy", G[:3, 3]-35*gx, G[:3, 3]+110*gx)]


def occlusion(q, G, B_M, camera, cad):
    corners, _ = board_points()
    points = corners @ B_M[:3, :3].T + B_M[:3, 3]
    origins = camera[:3, 3]
    result = {}
    for radius in (15, 25, 35):
        blocked = {}
        for name, a, b in link_segments(q, G, cad):
            ids = [i for i, p in enumerate(points) if segment_distance(origins, p, a, b) < radius]
            if ids:
                blocked[name] = ids
        ids = sorted(set(i for group in blocked.values() for i in group))
        result[str(radius)] = dict(blocked_corner_ids=ids, count=len(ids), components=blocked)
    result["actual_occlusion"] = "unknown_unmodeled_mount_cables_scene"
    return result


def target_for(layout, row):
    R, t = pose(row)
    C_M = transform(R, t)
    G = layout["T_B_cam"] @ C_M @ np.linalg.inv(layout["T_G_tag"])
    return C_M, G


def inverse(model, G, full=True):
    offset = np.array([108.53574445850342, 0., -10.207566461047406])
    p = G[:3, 3]+G[:3, :3] @ offset
    kwargs = dict(rotation=G[:3, :3].tolist()) if full else dict(
        pitch_deg=float(np.degrees(np.arctan2(-G[2, 0], G[2, 2]))))
    try:
        solution = model.inverse_geometric(p.tolist(), [0.]*4, **kwargs)
        return dict(status="pass", q_deg=solution["joint_deltas_deg"])
    except ValueError as exc:
        return dict(status="reject", reason=str(exc))


def evaluate(layout, rows, model, cad, K, D):
    values = []
    for row in rows:
        C_M, desired_G = target_for(layout, row)
        strict = inverse(model, desired_G)
        adjusted = inverse(model, desired_G, full=False)
        item = dict(id=row["id"], role=row["role"], image=image_check(C_M, K, D),
                    exact_ik=strict,
                    exact_occlusion=dict(status="unknown_no_exact_ik"),
                    adjustment=adjusted)
        if strict["status"] == "pass":
            state = model.forward_geometric(strict["q_deg"])
            G = np.asarray(state["T_base_ee"])
            B_M = G @ layout["T_G_tag"]
            item["exact_occlusion"] = occlusion(strict["q_deg"], G, B_M, layout["T_B_cam"], cad)
        if adjusted["status"] == "pass":
            state = model.forward_geometric(adjusted["q_deg"])
            G = np.asarray(state["T_base_ee"])
            B_M = G @ layout["T_G_tag"]
            corrected_C = np.linalg.inv(layout["T_B_cam"]) @ B_M
            centre = corrected_C @ [87.5, 62.5, 0., 1.]
            angle = np.degrees(np.linalg.norm(cv2.Rodrigues(C_M[:3, :3].T @ corrected_C[:3, :3])[0]))
            adjusted.update(T_cam_tag=corrected_C.tolist(), image=image_check(corrected_C, K, D),
                            corrected_exact_ik=inverse(model, G),
                            proposal_id=layout["name"]+"-r3-"+row["id"],
                            board_center_cam_mm=centre[:3].tolist(),
                            board_shift_mm=float(np.linalg.norm(centre[:3]-row["xyz_mm"])),
                            angle_change_deg=float(angle),
                            occlusion=occlusion(adjusted["q_deg"], G, B_M, layout["T_B_cam"], cad))
        values.append(item)
    return values


def coverage(values):
    eligible = [r for r in values if r["adjustment"]["status"] == "pass"
                and r["adjustment"]["image"]["status"] == "pass"
                and r["adjustment"]["occlusion"]["35"]["count"] == 0]
    fit = [r for r in eligible if r["role"] == "拟合"]
    pairs = []
    for left, right in combinations(eligible, 2):
        a, b = [np.array(r["adjustment"]["T_cam_tag"]) for r in (left, right)]
        centre = np.array([87.5, 62.5, 0., 1.])
        dist = float(np.linalg.norm((a @ centre-b @ centre)[:3]))
        angle = float(np.degrees(np.linalg.norm(cv2.Rodrigues(a[:3, :3].T @ b[:3, :3])[0])))
        if dist < 15 and angle < 5:
            pairs.append(dict(left=left["id"], right=right["id"], mm=dist, deg=angle))
    excitation = {}
    if len(fit) >= 3:
        rotations = [np.array(r["adjustment"]["T_cam_tag"])[:3, :3] for r in fit]
        logs = np.array([cv2.Rodrigues(a @ b.T)[0].ravel() for a, b in combinations(rotations, 2)])
        sv = np.linalg.svd(logs, compute_uv=False)
        excitation = dict(max_deg=float(np.degrees(np.max(np.linalg.norm(logs, axis=1)))),
                          axis_ratio=float(sv[1]/sv[0]),
                          secondary_rms_deg=float(np.degrees(sv[1]/np.sqrt(len(logs)))))
    return dict(proxy_eligible_ids=[r["id"] for r in eligible],
                fit=len(fit), holdout=sum(r["role"] == "留出" for r in eligible),
                spare_fit=sum(r["role"] == "备拟合" for r in eligible),
                spare_holdout=sum(r["role"] == "备留出" for r in eligible),
                near_pairs=pairs, excitation=excitation, actual_15_plus_5_verified=False)


def run(camera_path, sampling_path):
    camera = json.loads(camera_path.read_text(encoding="utf8"))
    intr, dist = camera["color"]["intrinsics"], camera["color"]["distortion"]
    K = np.array([[intr["fx"], 0, intr["cx"]], [0, intr["fy"], intr["cy"]], [0, 0, 1]])
    D = np.array([dist[k] for k in ("k1", "k2", "p1", "p2", "k3", "k4", "k5", "k6")])
    rows, model, cad = candidates(sampling_path), load_cad_tool_model(default_config()), CadTcpModel.load()
    result = dict(status="planning_assumptions_only", device_access=False,
                  T_base_cam_calibrated=None,
                  cad_sha256=hashlib.sha256((ROOT/"outputs/angle_control_20261211/config/tcp_cad_fixed.json").read_bytes()).hexdigest(),
                  camera_sha256=hashlib.sha256(camera_path.read_bytes()).hexdigest(), layouts=[])
    result["sampling_sha256"] = hashlib.sha256(sampling_path.read_bytes()).hexdigest()
    for layout in layouts():
        values = evaluate(layout, rows, model, cad, K, D)
        result["layouts"].append(dict(**{k: v.tolist() if isinstance(v, np.ndarray) else v
                                         for k, v in layout.items()}, rows=values, coverage=coverage(values)))
    return result


def draw_layouts(result, output):
    """Orthographic planning schematic at CAD reference q=0, not a photograph."""
    if output.exists():
        raise FileExistsError(output)
    canvas = np.full((1000, 1500, 3), 255, np.uint8)
    model = load_cad_tool_model(default_config())
    G = np.asarray(model.forward_geometric([0.]*4)["T_base_ee"])
    def text(label, point, scale=.55, color=(40, 40, 40)):
        cv2.putText(canvas, label, point, cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv2.LINE_AA)
    for index, layout in enumerate(result["layouts"]):
        for view in (0, 1):
            ox, oy = 750*view, 480*index
            text(layout["name"] + (" | side X-Z" if view == 0 else " | top X-Y"), (ox+30, oy+35), .8)
            def pixel(p):
                return (int(ox+70+.72*p[0]), int(oy+370-.57*p[2]) if view == 0
                        else int(oy+240-.72*p[1]))
            def line(a, b, color, thick=2):
                cv2.line(canvas, pixel(a), pixel(b), color, thick, cv2.LINE_AA)
            origin = np.zeros(3)
            line(origin, [850, 0, 0], (180, 180, 180), 1)
            line(origin, [0, 0, 570] if view == 0 else [0, 250, 0], (180, 180, 180), 1)
            text("B", pixel(origin), .6)
            text("+X", pixel([850, 0, 0]), .5)
            text("+Z" if view == 0 else "+Y", pixel([0, 0, 570] if view == 0 else [0, 250, 0]), .5)
            for _, a, b in link_segments([0.]*4, G, CadTcpModel.load()):
                line(a, b, (130, 130, 130), 6)
            B_M = G @ np.asarray(layout["T_G_tag"])
            panel = np.array([[0, 0, 0, 1], [175, 0, 0, 1], [175, 125, 0, 1], [0, 125, 0, 1]])
            verts = (B_M @ panel.T).T[:, :3]
            for a, b in zip(verts, np.roll(verts, -1, axis=0)):
                line(a, b, (30, 150, 30), 3)
            centre = (B_M @ [87.5, 62.5, 0, 1])[:3]
            camera = np.array(layout["T_B_cam"])
            p = camera[:3, 3]
            line(p, centre, (210, 180, 60), 1)
            line(G[:3, 3], centre, (160, 70, 140), 2)
            for k, label in ((0, "C.x"), (2, "C.z")):
                end = p + 65*camera[:3, k]
                cv2.arrowedLine(canvas, pixel(p), pixel(end), (190, 80, 20), 2, tipLength=.2)
                x, y = pixel(end)
                text(label, (x+5, y-5), .45)
            cv2.circle(canvas, pixel(p), 6, (190, 80, 20), -1)
            x, y = pixel(p)
            text("Camera (proposal)", (x-100, y+35), .5)
            x, y = pixel(G[:3, 3])
            text("G reference", (x-75, y+30), .5)
            x, y = pixel(centre)
            text("Board", (x+15, y-15), .55, (20, 120, 20))
            text("CAD reference q=0 | mm | mount/line envelopes not to scale", (ox+30, oy+435), .49)
    text("DESIGN ASSUMPTIONS ONLY - not measured camera extrinsics or a motion plan", (100, 975), .7)
    if not cv2.imwrite(str(output), canvas):
        raise OSError("Cannot write schematic")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--camera", type=Path, required=True)
    parser.add_argument("--sampling", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    result = run(args.camera, args.sampling)
    draw_layouts(result, args.output.with_suffix(".png"))
    with args.output.open("x", encoding="utf8", newline="\n") as out:
        json.dump(result, out, indent=2, allow_nan=False)
    with args.output.with_suffix(".csv").open("x", encoding="utf8", newline="") as out:
        names = ["layout", "id", "role", "image", "exact_ik", "exact_reason",
                 "replacement_id", "adjusted_ik", "adjusted_image", "proxy_blocked_35mm",
                 "actual_occlusion", "plan_q_deg", "board_center_cam_mm",
                 "board_shift_mm", "angle_change_deg", "adjusted_margin_px"]
        writer = csv.DictWriter(out, fieldnames=names, lineterminator="\n")
        writer.writeheader()
        for layout in result["layouts"]:
            for row in layout["rows"]:
                a = row["adjustment"]
                writer.writerow(dict(layout=layout["name"], id=row["id"], role=row["role"],
                                     image=row["image"]["status"], exact_ik=row["exact_ik"]["status"],
                                     exact_reason=row["exact_ik"].get("reason", ""),
                                     replacement_id=a.get("proposal_id", ""),
                                     adjusted_ik=a["status"], adjusted_image=a.get("image", {}).get("status", "unknown"),
                                     proxy_blocked_35mm=a.get("occlusion", {}).get("35", {}).get("count", "unknown"),
                                     plan_q_deg=json.dumps(a.get("q_deg")),
                                     board_center_cam_mm=json.dumps(a.get("board_center_cam_mm")),
                                     board_shift_mm=a.get("board_shift_mm", ""),
                                     angle_change_deg=a.get("angle_change_deg", ""),
                                     adjusted_margin_px=a.get("image", {}).get("margin_px", ""),
                                     actual_occlusion="unknown"))
