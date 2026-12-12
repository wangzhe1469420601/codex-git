"""Offline-first CLI. Only the explicit 'camera' command opens camera hardware."""

import argparse
from datetime import datetime
import hashlib
import json
from pathlib import Path

import numpy as np

from .board import detect, make_board
from .camera import capture, write_json, write_png


def read_json(path):
    return json.loads(Path(path).read_text(encoding="utf-8-sig"))


def required_text(document, key):
    value = document.get(key)
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"Require nonempty string: {key}")
    return value


def timestamp(document, key):
    value = document.get(key)
    if type(value) is not int:
        raise ValueError(f"Require integer timestamp, not bool: {key}")
    return value


def timestamp_pair(document, key):
    value = document.get(key)
    if not isinstance(value, list) or len(value) != 2 or any(type(v) is not int for v in value):
        raise ValueError(f"Require two integer timestamps, not bool: {key}")
    return value


def add_sample(camera_file, frame_index, pose_file, board_file, samples_file):
    from .geometry import validate_transform
    from .robot_kinematics import validate_frame_contract

    camera = read_json(camera_file)
    board = read_json(board_file)
    pose = read_json(pose_file)
    contract = validate_frame_contract(pose)
    if camera["status"] != "stream_verified":
        raise ValueError("Camera preflight must pass first")
    if board.get("physical_dimensions_confirmed") is not True or board.get("rigid_mount_confirmed") is not True:
        raise ValueError("Confirm measured board dimensions and rigid EE mount before sampling")
    if pose.get("units") != "m_rad" or pose.get("fk_verified") is not True or pose.get("stationary_verified") is not True:
        raise ValueError("Require verified FK, stationary measured feedback, and m_rad units")
    pose_identity = {key: required_text(pose, key) for key in (
        "robot_identity", "frame_definition", "fk_model_sha256", "target_mount_id", "camera_mount_id")}
    capture_id = required_text(camera, "capture_id")
    clock_id = required_text(camera, "host_clock_id")
    serial = required_text(camera, "serial")
    if required_text(pose, "host_clock_id") != clock_id:
        raise ValueError("Camera and pose host clock identities differ")
    if required_text(pose, "camera_capture_id") != capture_id:
        raise ValueError("Pose belongs to another camera capture")
    if camera.get("units") != "m_rad" or camera.get("aligned_to") != "color":
        raise ValueError("Require camera m_rad units and color alignment")
    validate_transform(pose["T_base_ee"])
    frame = camera["frames"][frame_index]
    # Compare host timestamps only within the same host/boot clock domain.
    start, end = timestamp_pair(pose, "stationary_interval_host_monotonic_ns")
    stream_started = timestamp(camera, "stream_started_monotonic_ns")
    flush_completed = timestamp(camera, "buffer_flush_completed_monotonic_ns")
    received = timestamp(frame, "host_received_monotonic_ns")
    if not start <= stream_started <= flush_completed <= received <= end:
        raise ValueError("Require stationary start <= stream start <= flush <= frame receipt <= stationary end")
    discarded = timestamp_pair(camera, "discarded_camera_timestamps_us")
    frame_stamps = timestamp_pair(frame, "camera_timestamps_us")
    if any(current <= previous for current, previous in zip(frame_stamps, discarded)):
        raise ValueError("Both camera timestamps must follow the discarded frames")
    if pose.get("camera_buffer_flushed_in_stationary_interval") is not True:
        raise ValueError("Require camera buffer flush after stationarity was established")
    frame_path = Path(camera_file).parent / frame["file"]
    if hashlib.sha256(frame_path.read_bytes()).hexdigest() != frame["sha256"]:
        raise ValueError("Camera frame hash mismatch")
    with np.load(frame_path) as arrays:
        result = detect(arrays["rgb"], board, camera["color"]["intrinsics"], camera["color"]["distortion"])
    if result["reprojection_error_px"] > 1.0:
        raise ValueError(f"Board reprojection error too high: {result['reprojection_error_px']:.3f} px")
    identity = {**contract, "camera": camera["color"], "serial": serial, "board": board,
                "units": "m_rad", "resolution": camera["resolution"],
                "depth_scale_m_per_raw_unit": camera["depth_scale_m_per_raw_unit"],
                "aligned_to": camera["aligned_to"], "host_clock_id": clock_id, **pose_identity}
    existing = read_json(samples_file) if Path(samples_file).exists() else {"samples": [], **identity}
    for key, expected in identity.items():
        if existing.get(key) != expected:
            raise ValueError(f"Session identity changed: {key}")
    if any(s["frame_sha256"] == frame["sha256"] for s in existing["samples"]):
        raise ValueError("Duplicate camera frame")
    result.update(**contract, T_base_ee=pose["T_base_ee"], frame_sha256=frame["sha256"],
                  camera_timestamps_us=frame["camera_timestamps_us"], host_received_at=frame["host_received_at"],
                  host_received_monotonic_ns=received, host_clock_id=clock_id, camera_capture_id=capture_id,
                  camera_frame_index=frame_index % len(camera["frames"]),
                  camera_manifest_sha256=hashlib.sha256(Path(camera_file).read_bytes()).hexdigest(),
                  camera_capture_evidence={key: value for key, value in camera.items() if key != "frames"},
                  camera_frame_evidence=frame, robot_pose_evidence=pose, evidence_kind="physical")
    existing["samples"].append(result)
    write_json(samples_file, existing)
    return {"sample_count": len(existing["samples"]), "reprojection_error_px": result["reprojection_error_px"]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    robot = commands.add_parser("robot-state", help="Offline CAD Base/EE/TCP conversion; no camera")
    inputs = robot.add_mutually_exclusive_group(required=True)
    inputs.add_argument("--joint-rad", nargs=4, type=float, metavar=("BASE", "SHOULDER", "ELBOW", "WRIST"))
    inputs.add_argument("--actual-ticks", nargs=6, type=int)
    vectors = robot.add_mutually_exclusive_group(required=True)
    vectors.add_argument("--point-base", nargs=3, type=float)
    vectors.add_argument("--direction-base", nargs=3, type=float)
    robot.add_argument("--gripper-rad", type=float, default=0.)
    robot.add_argument("--model", help="Optional explicit model config; defaults to user-selected wrist45")
    cam = commands.add_parser("camera")
    cam.add_argument("output")
    cam.add_argument("--frames", type=int, default=20)
    cam.add_argument("--serial", default="AY6M86300C8")
    board = commands.add_parser("board")
    board.add_argument("output")
    board.add_argument("--config", default="config/board.json")
    detect_cmd = commands.add_parser("detect")
    detect_cmd.add_argument("camera_json")
    detect_cmd.add_argument("--frame", type=int, default=-1)
    detect_cmd.add_argument("--board", default="config/board.json")
    sample = commands.add_parser("add-sample")
    sample.add_argument("camera_json")
    sample.add_argument("pose_json")
    sample.add_argument("samples_json")
    sample.add_argument("--frame", type=int, default=-1)
    sample.add_argument("--board", default="config/board.json")
    solve = commands.add_parser("solve")
    solve.add_argument("samples_json")
    solve.add_argument("output")
    args = parser.parse_args()
    if args.command == "robot-state":
        from .api import robot_coordinates
        from .robot_kinematics import pose_from_ticks, MissingEncoderMapping, load_model
        from .geometry import base_ee_tcp_coordinates
        model = load_model(args.model) if args.model else load_model()
        if args.actual_ticks is not None:
            try:
                pose = pose_from_ticks(args.actual_ticks, model)
            except MissingEncoderMapping as exc:
                print(json.dumps({"status": "actual_encoder_mapping_unavailable",
                                  "missing_fields": exc.missing_fields,
                                  "T_base_ee": None, "T_base_tcp": None,
                                  "hardware_xyz_ready": False, "device_access": False}, indent=2))
                raise SystemExit(2)
            if args.gripper_rad != 0.:
                raise ValueError("Do not mix --gripper-rad with actual ticks; gripper tick is preserved")
            result = {**pose, **base_ee_tcp_coordinates(pose["T_base_ee"], pose["T_ee_tcp"],
                        point_base=args.point_base, direction_base=args.direction_base)}
        else:
            result = robot_coordinates(args.joint_rad, point_base=args.point_base,
                                       direction_base=args.direction_base, gripper_angle_rad=args.gripper_rad,
                                       model=model)
        result = {k: v.tolist() if isinstance(v, np.ndarray) else v for k, v in result.items()}
    elif args.command == "camera":
        result = capture(args.output, args.frames, args.serial)
        result = {k: v for k, v in result.items() if k != "frames"}
    elif args.command == "board":
        cfg = read_json(args.config)
        image = make_board(cfg).generateImage((cfg["squares_x"]*300, cfg["squares_y"]*300), marginSize=0, borderBits=1)
        write_png(args.output, image)
        result = {"file": args.output, "print_width_mm": cfg["squares_x"]*cfg["square_length_m"]*1000,
                  "print_height_mm": cfg["squares_y"]*cfg["square_length_m"]*1000,
                  "note": "Print at specified physical dimensions; measure squares before use"}
    elif args.command == "detect":
        cam = read_json(args.camera_json)
        frame = cam["frames"][args.frame]
        arrays = np.load(Path(args.camera_json).parent / frame["file"])
        result = detect(arrays["rgb"], read_json(args.board), cam["color"]["intrinsics"], cam["color"]["distortion"])
    elif args.command == "add-sample":
        result = add_sample(args.camera_json, args.frame, args.pose_json, args.board, args.samples_json)
    else:
        from .solver import solve_samples
        from .robot_kinematics import validate_frame_contract
        session = read_json(args.samples_json)
        contract = validate_frame_contract(session)
        for sample_record in session["samples"]:
            validate_frame_contract(sample_record)
        if not all(s.get("evidence_kind") == "physical" for s in session["samples"]):
            raise ValueError("CLI calibration requires physical sample evidence")
        result = solve_samples(session["samples"])
        transform = np.asarray(result["T_base_cam"], dtype=float)
        result.update(**contract, calibrated_at=datetime.now().astimezone().isoformat(),
                      camera=session["camera"], depth_scale_m_per_raw_unit=session["depth_scale_m_per_raw_unit"],
                      camera_serial=session["serial"], board=session["board"], robot_identity=session["robot_identity"],
                      resolution=session["resolution"], aligned_to=session["aligned_to"],
                      target_mount_id=session["target_mount_id"],
                      camera_mount_id=session["camera_mount_id"], host_clock_id=session["host_clock_id"],
                      quaternion_order="xyzw",
                      rotation_base_cam=transform[:3, :3].tolist(), translation_base_cam_m=transform[:3, 3].tolist(),
                      valid_sample_count=len(result["inlier_indices"]), status="solved_pending_physical_validation",
                      transform_convention="T_a_b maps column coordinates b into a",
                      physical_accuracy_verified=False)
        write_json(args.output, result)
    # ASCII JSON escapes keep redirected output portable across Windows codepages.
    print(json.dumps(result, ensure_ascii=True, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
