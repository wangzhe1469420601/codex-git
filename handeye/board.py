"""ChArUco board generation and measured board pose detection."""

import cv2
import numpy as np

from .geometry import validate_transform


def make_board(config):
    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, config["dictionary"]))
    return cv2.aruco.CharucoBoard((config["squares_x"], config["squares_y"]),
                                config["square_length_m"], config["marker_length_m"], dictionary)


def camera_matrix(intrinsics):
    return np.array([[intrinsics["fx"], 0, intrinsics["cx"]],
                     [0, intrinsics["fy"], intrinsics["cy"]], [0, 0, 1]], dtype=float)


def distortion_vector(distortion):
    return np.array([distortion.get(k, 0) for k in ("k1", "k2", "p1", "p2", "k3", "k4", "k5", "k6")], dtype=float)


def detect(rgb, config, intrinsics, distortion):
    board = make_board(config)
    K, D = camera_matrix(intrinsics), distortion_vector(distortion)
    if not np.isfinite(K).all() or not np.isfinite(D).all() or K[0,0] <= 0 or K[1,1] <= 0:
        raise ValueError("Camera parameters must be finite with positive focal lengths")
    params = cv2.aruco.CharucoParameters()
    params.cameraMatrix, params.distCoeffs = K, D
    detector = cv2.aruco.CharucoDetector(board, params)
    corners, ids, _, _ = detector.detectBoard(cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY))
    if ids is None or len(ids) < 8:
        raise ValueError("At least eight ChArUco corners are required")
    if board.checkCharucoCornersCollinear(ids):
        raise ValueError("Detected ChArUco corners are collinear")
    objects, images = board.matchImagePoints(corners, ids)
    ok, rv, tv = cv2.solvePnP(objects, images, K, D, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        raise ValueError("Board pose solvePnP failed")
    if not np.isfinite(rv).all() or not np.isfinite(tv).all():
        raise ValueError("Board pose must be finite")
    rotation = cv2.Rodrigues(rv)[0]
    camera_points = objects.reshape(-1,3) @ rotation.T + tv.reshape(3)
    if np.any(camera_points[:,2] <= 0):
        raise ValueError("Board points are behind camera")
    projected = cv2.projectPoints(objects, rv, tv, K, D)[0].reshape(-1,2)
    errors = np.linalg.norm(projected-images.reshape(-1,2), axis=1)
    if not np.isfinite(errors).all():
        raise ValueError("Reprojection errors must be finite")
    transform = np.eye(4)
    transform[:3,:3], transform[:3,3] = rotation, tv.reshape(3)
    validate_transform(transform)
    return {"T_cam_target": transform.tolist(), "corner_count": len(ids),
            "corner_ids": ids.reshape(-1).tolist(), "image_points_px": images.reshape(-1,2).tolist(),
            "object_points_m": objects.reshape(-1,3).tolist(),
            "reprojection_error_px": float(np.sqrt(np.mean(errors**2)))}
