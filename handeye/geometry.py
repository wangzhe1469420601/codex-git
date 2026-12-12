"""Rigid geometry: T_parent_child maps child column vectors into parent.

Translations and optical-axis depth are metres. Rotation vectors are radians.
No hardware access; dependencies are NumPy and OpenCV only.
"""

from collections.abc import Mapping

import cv2
import numpy as np


def _finite_array(value, shape, name):
    try:
        result = np.asarray(value, dtype=np.float64)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{name} must be a finite numeric array") from exc
    if result.shape != shape or not np.all(np.isfinite(result)):
        raise ValueError(f"{name} must have shape {shape} and contain finite values")
    return result


def validate_transform(T):
    """Return an independent float64 4x4 SE(3) array, or raise ValueError.

    Rotation and last-row tolerance is 1e-6 (absolute, no relative tolerance).
    Reflections, scale, and nonfinite data are rejected, never repaired.
    """
    T = _finite_array(T, (4, 4), "T")
    if not np.allclose(T[3], [0, 0, 0, 1], atol=1e-6, rtol=0):
        raise ValueError("T must have homogeneous last row [0, 0, 0, 1]")
    R = T[:3, :3]
    if not np.allclose(R.T @ R, np.eye(3), atol=1e-6, rtol=0):
        raise ValueError("T rotation must be orthonormal")
    if not np.isclose(np.linalg.det(R), 1.0, atol=1e-6, rtol=0):
        raise ValueError("T rotation must have determinant +1")
    return T.copy()


def invert_transform(T):
    """Return T_child_parent for an SE(3) T_parent_child."""
    T = validate_transform(T)
    result = np.eye(4)
    result[:3, :3] = T[:3, :3].T
    result[:3, 3] = -result[:3, :3] @ T[:3, 3]
    return result


def transform_point(T, p):
    """Transform a finite 3-vector; returns a (3,) NumPy array in metres."""
    T = validate_transform(T)
    p = _finite_array(p, (3,), "p")
    return T[:3, :3] @ p + T[:3, 3]


def transform_direction(T, vector):
    """Rotate a direction/displacement without translation or normalization."""
    return validate_transform(T)[:3, :3] @ _finite_array(vector, (3,), "vector")


def base_ee_tcp_coordinates(T_base_ee, T_ee_tcp, *, point_base=None,
                            direction_base=None):
    """Convert exactly one Base point or vector to EE/TCP and back.

    No camera extrinsic is needed. Points and translations use metres;
    directions retain their original magnitude and units.
    """
    if (point_base is None) == (direction_base is None):
        raise ValueError("Provide exactly one of point_base or direction_base")
    a, y = validate_transform(T_base_ee), validate_transform(T_ee_tcp)
    c = validate_transform(a @ y)
    ai, ci = invert_transform(a), invert_transform(c)
    result = dict(T_base_ee=a, T_ee_base=ai, T_ee_tcp=y,
                  T_base_tcp=c, T_tcp_base=ci, units="m_rad")
    kind = "point" if point_base is not None else "direction"
    value = _finite_array(point_base if kind == "point" else direction_base,
                          (3,), kind)
    apply = transform_point if kind == "point" else transform_direction
    result[f"{kind}_base"] = value.copy()
    for frame, forward, reverse in (("ee", a, ai), ("tcp", c, ci)):
        local = apply(reverse, value)
        recovered = apply(forward, local)
        result[f"{kind}_{frame}"] = local
        result[f"{kind}_base_from_{frame}"] = recovered
        result[f"roundtrip_error_{frame}"] = float(np.linalg.norm(recovered-value))
    result["roundtrip_error_units"] = "m" if kind == "point" else "input_vector_units"
    return result


def pixel_to_camera(u, v, depth_m, intrinsics, distortion=None):
    """Back-project a pixel using optical-axis Z depth, not range.

    intrinsics: zero-skew OpenCV 3x3 K, or mapping with fx, fy, cx, cy.
    distortion: None, empty, or OpenCV Brown coefficients of length 4, 5, 8;
    length 8 order is k1,k2,p1,p2,k3,k4,k5,k6 (rational model).
    Inputs must refer to the same image (e.g. matching aligned depth).
    Returns a (3,) camera-frame position in metres. No orientation is inferred.
    """
    pixel_depth = _finite_array([u, v, depth_m], (3,), "pixel/depth")
    if pixel_depth[2] <= 0:
        raise ValueError("depth_m must be positive optical-axis depth in metres")
    if isinstance(intrinsics, Mapping):
        try:
            K = np.array([[intrinsics["fx"], 0, intrinsics["cx"]],
                          [0, intrinsics["fy"], intrinsics["cy"]],
                          [0, 0, 1]], dtype=np.float64)
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError("intrinsics requires numeric fx, fy, cx, cy") from exc
    else:
        K = intrinsics
    K = _finite_array(K, (3, 3), "intrinsics")
    if (K[0, 0] <= 0 or K[1, 1] <= 0
            or not np.allclose(K[2], [0, 0, 1], atol=1e-12, rtol=0)
            or abs(K[0, 1]) > 1e-12 or abs(K[1, 0]) > 1e-12):
        raise ValueError("intrinsics must be a zero-skew OpenCV camera matrix")
    if distortion is None:
        coefficients = np.zeros(5)
    else:
        coefficients = np.asarray(distortion, dtype=np.float64)
        if coefficients.ndim not in (1, 2) or (
                coefficients.ndim == 2 and 1 not in coefficients.shape):
            raise ValueError("distortion must be a coefficient vector")
        coefficients = coefficients.reshape(-1)
        if coefficients.size == 0:
            coefficients = np.zeros(5)
        if coefficients.size not in (4, 5, 8) or not np.all(np.isfinite(coefficients)):
            raise ValueError("distortion must have 4, 5 or 8 finite Brown coefficients")
    pixels = pixel_depth[:2].reshape(1, 1, 2)
    normalized = cv2.undistortPoints(
        pixels, K, coefficients,
        criteria=(cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 100, 1e-12),
    ).reshape(2)
    # Reject failure to invert instead of returning an arbitrary ray.
    ray = np.array([normalized[0], normalized[1], 1.0])
    projected, _ = cv2.projectPoints(ray.reshape(1, 3), np.zeros(3),
                                     np.zeros(3), K, coefficients)
    if (not np.all(np.isfinite(ray))
            or np.linalg.norm(projected.reshape(2) - pixel_depth[:2]) > 1e-5):
        raise ValueError("Brown distortion inversion did not converge for this pixel")
    return ray * pixel_depth[2]


def convert_target(T_base_cam, T_base_ee, point_cam=None, pose_cam=None,
                   T_ee_tcp=None):
    """Convert exactly one camera-frame point OR target pose to base/EE/TCP.

    Returns a dict with point_base, point_ee, point_tcp, pose_base, pose_ee,
    pose_tcp. Inactive representations are None. Without T_ee_tcp, TCP entries
    are None. Pose inputs also provide their origin as point_*; point inputs
    NEVER synthesize pose_*. Outputs are NumPy arrays (metres).
    """
    if (point_cam is None) == (pose_cam is None):
        raise ValueError("provide exactly one of point_cam or pose_cam")
    T_base_cam = validate_transform(T_base_cam)
    T_ee_base = invert_transform(T_base_ee)
    T_tcp_ee = None if T_ee_tcp is None else invert_transform(T_ee_tcp)
    result = {key: None for key in (
        "point_base", "point_ee", "point_tcp", "pose_base", "pose_ee", "pose_tcp")}
    if pose_cam is not None:
        result["pose_base"] = T_base_cam @ validate_transform(pose_cam)
        result["pose_ee"] = T_ee_base @ result["pose_base"]
        if T_tcp_ee is not None:
            result["pose_tcp"] = T_tcp_ee @ result["pose_ee"]
        for frame in ("base", "ee", "tcp"):
            if result[f"pose_{frame}"] is not None:
                result[f"point_{frame}"] = result[f"pose_{frame}"][:3, 3].copy()
    else:
        result["point_base"] = transform_point(T_base_cam, point_cam)
        result["point_ee"] = transform_point(T_ee_base, result["point_base"])
        if T_tcp_ee is not None:
            result["point_tcp"] = transform_point(T_tcp_ee, result["point_ee"])
    return result


def rotation_to_quaternion_xyzw(rotation):
    """Return normalized [x,y,z,w], canonical sign w>=0, including near pi."""
    T = np.eye(4)
    T[:3, :3] = _finite_array(rotation, (3, 3), "rotation")
    validate_transform(T)
    vector = cv2.Rodrigues(T[:3, :3])[0].reshape(3)
    angle = float(np.linalg.norm(vector))
    if angle < 1e-12:
        return np.array([0.0, 0.0, 0.0, 1.0])
    quaternion = np.r_[vector * (np.sin(angle / 2) / angle), np.cos(angle / 2)]
    quaternion /= np.linalg.norm(quaternion)
    return quaternion if quaternion[3] >= 0 else -quaternion
