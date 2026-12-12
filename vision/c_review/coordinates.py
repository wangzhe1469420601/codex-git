"""Offline point conversion only. No motion or calibration publication."""
import cv2
import numpy as np


def point_chain(uv, aligned_z_m, K, D, base_from_camera, base_from_object_R,
                object_to_tcp_m):
    """Object origin is the observed 3D point; TCP offset in object axes."""
    u, v = uv
    if not (0 <= u < 1280 and 0 <= v < 720 and np.isfinite(aligned_z_m)
            and aligned_z_m > 0):
        raise ValueError("invalid aligned observation")
    if base_from_camera is None:
        raise ValueError("missing extrinsic")
    T, R, offset = map(lambda x: np.asarray(x, float),
                       (base_from_camera, base_from_object_R, object_to_tcp_m))
    if T.shape != (4, 4) or not np.allclose(T[3], [0, 0, 0, 1]):
        raise ValueError("invalid transform")
    for rot in (T[:3, :3], R):
        if rot.shape != (3, 3) or not np.allclose(rot.T @ rot, np.eye(3)) or np.linalg.det(rot) < 0:
            raise ValueError("invalid rotation")
    xy = cv2.undistortPoints(np.array([[[u, v]]], float), K, D).ravel()
    camera = aligned_z_m * np.r_[xy, 1.]
    base = T[:3, :3] @ camera + T[:3, 3]
    if offset.shape != (3,) or not np.isfinite(np.r_[base, offset]).all():
        raise ValueError("invalid point")
    return camera, base, base + R @ offset

