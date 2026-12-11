"""Offline heldout closure and camera-frame depth consistency, without fitting.

T_parent_child maps child column vectors to parent; all translations are metres.
Numerical consistency is not independent base-frame metrology or grasp accuracy.
"""

from collections.abc import Mapping
from numbers import Real

import cv2
import numpy as np

from .geometry import invert_transform, pixel_to_camera, validate_transform


def _positive(value, name):
    if (isinstance(value, bool) or not isinstance(value, Real)
            or not np.isfinite(value) or value <= 0):
        raise ValueError(f"{name} must be finite and positive")
    return float(value)


def _summary(values):
    values = np.asarray(values, dtype=float)
    if not values.size or not np.all(np.isfinite(values)):
        raise ValueError("Cannot summarize empty or nonfinite residuals")
    return {"count": int(values.size), "mean": float(np.mean(values)),
            "median": float(np.median(values)),
            "rms": float(np.sqrt(np.mean(values**2))),
            "p95": float(np.percentile(values, 95)), "max": float(np.max(values))}


def _points(value, dimensions, name):
    try:
        points = np.asarray(value, dtype=float)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{name} must be a finite numeric array") from exc
    if points.ndim == 3 and points.shape[1:] == (1, dimensions):
        points = points[:, 0, :]
    if (points.ndim != 2 or points.shape[1] != dimensions
            or not len(points) or not np.all(np.isfinite(points))):
        raise ValueError(f"{name} must be a nonempty finite Nx{dimensions} array")
    return np.ascontiguousarray(points)


def _paired_points(mapping):
    try:
        objects = _points(mapping["object_points_m"], 3, "object_points_m")
        images = _points(mapping["image_points_px"], 2, "image_points_px")
    except KeyError as exc:
        raise ValueError("object_points_m and image_points_px are both required") from exc
    if len(objects) != len(images):
        raise ValueError("object_points_m and image_points_px must have equal length")
    return objects, images


def _camera_parameters(intrinsics, distortion):
    try:
        if isinstance(intrinsics, Mapping):
            intrinsics = [[intrinsics["fx"], 0, intrinsics["cx"]],
                          [0, intrinsics["fy"], intrinsics["cy"]], [0, 0, 1]]
        K = np.asarray(intrinsics, dtype=float)
        if (K.shape != (3, 3) or not np.all(np.isfinite(K))
                or K[0, 0] <= 0 or K[1, 1] <= 0
                or not np.allclose(K[2], [0, 0, 1], atol=1e-12, rtol=0)
                or abs(K[0, 1]) > 1e-12 or abs(K[1, 0]) > 1e-12):
            raise ValueError("intrinsics must be a finite zero-skew OpenCV camera matrix")
        if isinstance(distortion, Mapping):
            distortion = [distortion.get(key, 0) for key in
                          ("k1", "k2", "p1", "p2", "k3", "k4", "k5", "k6")]
        D = np.zeros(5) if distortion is None else np.asarray(distortion, dtype=float)
        if D.ndim not in (1, 2) or (D.ndim == 2 and 1 not in D.shape):
            raise ValueError("distortion must be a coefficient vector")
        D = D.reshape(-1)
        if not D.size:
            D = np.zeros(5)
        if D.size not in (4, 5, 8) or not np.all(np.isfinite(D)):
            raise ValueError("distortion must have 4, 5 or 8 finite Brown coefficients")
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError(f"Invalid camera parameters: {exc}") from exc
    return K, D


def _camera_points(objects, transform):
    points = objects @ transform[:3, :3].T + transform[:3, 3]
    if not np.all(np.isfinite(points)) or np.any(points[:, 2] <= 0):
        raise ValueError("Board points are behind camera or nonfinite")
    return points


def _rotation_coverage(transforms):
    vectors = [cv2.Rodrigues(left[:3, :3] @ right[:3, :3].T)[0].reshape(3)
               for i, left in enumerate(transforms) for right in transforms[:i]]
    keys = ("max_relative_rotation_deg", "second_to_first_axis_ratio",
            "secondary_rotation_rms_deg")
    if not vectors:
        return {"pair_count": 0, **dict.fromkeys(keys)}
    singular = np.linalg.svd(vectors, compute_uv=False)
    second = singular[1] if len(singular) > 1 else 0.0
    return {"pair_count": len(vectors),
            keys[0]: float(np.degrees(np.max(np.linalg.norm(vectors, axis=1)))),
            keys[1]: float(second / singular[0]) if singular[0] > 1e-12 else 0.0,
            keys[2]: float(np.degrees(second / np.sqrt(len(vectors))))}


def evaluate_samples(samples, T_base_cam, T_ee_target, *, intrinsics=None,
                     distortion=None, translation_threshold_mm=5.0,
                     rotation_threshold_deg=1.0):
    """Evaluate every heldout pose against frozen X/Y, without rejection/refit.

    Each sample requires T_base_ee and T_cam_target. Optional object_points_m
    and image_points_px must appear together. Camera parameters come from the
    keyword arguments or per-sample camera={intrinsics: ..., distortion: ...}
    (per-sample fields take precedence). Intrinsics accepts K or fx/fy/cx/cy;
    distortion accepts a Brown 4/5/8-vector or coefficient mapping.

    Closure: A Y versus X B, in mm/deg. Robot reprojection uses inv(X) A Y,
    NOT B or an input reprojection_error_px. Missing corner data gives None,
    not zero. All closure errors must pass thresholds for passed=True;
    reprojection and rotation coverage are diagnostic, without implicit gates.
    Caller owns train/heldout separation. Empty/invalid inputs raise ValueError.
    Returns JSON-compatible statistics, per-sample results and failed indices.
    """
    translation_threshold_mm = _positive(translation_threshold_mm, "translation_threshold_mm")
    rotation_threshold_deg = _positive(rotation_threshold_deg, "rotation_threshold_deg")
    if rotation_threshold_deg > 180:
        raise ValueError("rotation_threshold_deg must not exceed 180 degrees")
    X, Y = validate_transform(T_base_cam), validate_transform(T_ee_target)
    X_inverse = invert_transform(X)
    try:
        samples = list(samples)
    except TypeError as exc:
        raise ValueError("samples must be a nonempty iterable of mappings") from exc
    if not samples:
        raise ValueError("samples must not be empty")
    robot, camera, rows, reprojection_errors = [], [], [], []
    for index, sample in enumerate(samples):
        if not isinstance(sample, Mapping):
            raise ValueError(f"sample {index} must be a mapping")
        try:
            A = validate_transform(sample["T_base_ee"])
            B = validate_transform(sample["T_cam_target"])
            left, right = A @ Y, X @ B
            translation_mm = float(np.linalg.norm(left[:3, 3] - right[:3, 3]) * 1000)
            delta = left[:3, :3] @ right[:3, :3].T
            rotation_deg = float(np.degrees(np.arccos(np.clip((np.trace(delta)-1)/2, -1, 1))))
            predicted = X_inverse @ left
            projection_summary = None
            if "object_points_m" in sample or "image_points_px" in sample:
                objects, images = _paired_points(sample)
                parameters = sample.get("camera", {})
                if not isinstance(parameters, Mapping):
                    raise ValueError("sample camera must be a mapping")
                K, D = _camera_parameters(parameters.get("intrinsics", intrinsics),
                                          parameters.get("distortion", distortion))
                _camera_points(objects, predicted)
                projected = cv2.projectPoints(objects, cv2.Rodrigues(predicted[:3, :3])[0],
                                               predicted[:3, 3], K, D)[0].reshape(-1, 2)
                errors = np.linalg.norm(projected - images, axis=1)
                projection_summary = _summary(errors)
                reprojection_errors.extend(errors.tolist())
            rows.append({"index": index, "translation_mm": translation_mm,
                         "rotation_deg": rotation_deg,
                         "passed": bool(translation_mm <= translation_threshold_mm
                                        and rotation_deg <= rotation_threshold_deg),
                         "T_cam_target_predicted": predicted.tolist(),
                         "robot_reprojection_error_px": projection_summary})
            robot.append(A)
            camera.append(B)
        except (KeyError, TypeError, ValueError, cv2.error) as exc:
            raise ValueError(f"Invalid sample {index}: {exc}") from exc
    failed = [row["index"] for row in rows if not row["passed"]]
    return {
        "sample_count": len(rows), "sample_residuals": rows,
        "residuals": {key: _summary([row[key] for row in rows])
                      for key in ("translation_mm", "rotation_deg")},
        "robot_reprojection_error_px": _summary(reprojection_errors) if reprojection_errors else None,
        "reprojection_sample_count": sum(row["robot_reprojection_error_px"] is not None for row in rows),
        "failed_indices": failed, "passed": not failed,
        "thresholds": {"translation_mm": translation_threshold_mm,
                       "rotation_deg": rotation_threshold_deg},
        "rotation_coverage": {"robot": _rotation_coverage(robot), "camera": _rotation_coverage(camera)},
        "convention": "A_i Y = X B_i; X=T_base_cam; Y=T_ee_target; metres",
        "physical_verified": False, "status": "offline_evaluation",
    }


def evaluate_depth_consistency(detections, aligned_depth, intrinsics,
                               distortion=None, *, depth_scale_m=0.001):
    """Compare aligned optical-axis Z with physical board corners in camera frame.

    detections is ONE board.detect result mapping, not a multi-frame list.
    It requires T_cam_target, object_points_m and image_points_px. aligned_depth
    is a 2D array in raw units; multiply by depth_scale_m to obtain metres.
    Its image coordinates/calibration and capture time must match detections.
    Nearest-pixel sampling uses floor(uv+0.5); that integer pixel is undistorted
    before p_cam = Z * [xn, yn, 1]. No clamping, interpolation or hole filling.

    Invalid depth and out-of-bounds corners remain explicit rows. Zero usable
    depths or invalid structural inputs raise ValueError. Quantization and
    PnP/board/alignment errors contribute to the residuals. Depth is a separate
    sensor channel, NOT independent mechanical ground truth or base metrology.
    """
    scale = _positive(depth_scale_m, "depth_scale_m")
    if not isinstance(detections, Mapping):
        raise ValueError("detections must be a single board detection mapping")
    try:
        B = validate_transform(detections["T_cam_target"])
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError(f"Invalid detection transform: {exc}") from exc
    objects, images = _paired_points(detections)
    predicted_points = _camera_points(objects, B)
    K, D = _camera_parameters(intrinsics, distortion)
    try:
        depth = np.asarray(aligned_depth, dtype=float)
    except (TypeError, ValueError) as exc:
        raise ValueError("aligned_depth must be a numeric 2D image") from exc
    if depth.ndim != 2 or not depth.size:
        raise ValueError("aligned_depth must be a nonempty 2D image")
    rows, corner_errors, signed_errors = [], [], []
    height, width = depth.shape
    for index, (uv, predicted) in enumerate(zip(images, predicted_points)):
        row = {"index": index, "valid": False, "reason": None,
               "pixel_depth_px": None, "p_cam_m": None,
               "p_board_cam_m": predicted.tolist(), "corner_error_mm": None,
               "signed_depth_error_mm": None}
        # Bounds checked before rounding/casting; out-of-image data is not clamped.
        if not (0 <= uv[0] < width and 0 <= uv[1] < height):
            row["reason"] = "outside_depth_image"
        else:
            u, v = (int(np.floor(coordinate + .5)) for coordinate in uv)
            row["pixel_depth_px"] = [u, v]
            if u >= width or v >= height:
                row["reason"] = "outside_depth_image"
            else:
                z = float(depth[v, u]) * scale
                if not np.isfinite(z) or z <= 0:
                    row["reason"] = "invalid_depth"
                else:
                    point = pixel_to_camera(u, v, z, K, D)
                    corner_error = float(np.linalg.norm(point - predicted) * 1000)
                    signed_error = float((point[2] - predicted[2]) * 1000)
                    row.update(valid=True, p_cam_m=point.tolist(),
                               corner_error_mm=corner_error, signed_depth_error_mm=signed_error)
                    corner_errors.append(corner_error)
                    signed_errors.append(signed_error)
        rows.append(row)
    if not corner_errors:
        raise ValueError("No usable depth at any detected board corner")
    return {
        "corner_count": len(rows), "valid_count": len(corner_errors),
        "invalid_count": len(rows) - len(corner_errors), "point_residuals": rows,
        "residuals": {"corner_error_mm": _summary(corner_errors),
                      "depth_error_mm": _summary(np.abs(signed_errors))},
        "depth_bias_mm": float(np.mean(signed_errors)), "depth_scale_m": scale,
        "reference_frame": "camera", "reference": "T_cam_target physical board corners",
        "depth_channel_independent": True, "independent_mechanical_reference": False,
        "physical_verified": False, "status": "sensor_consistency_only",
    }
