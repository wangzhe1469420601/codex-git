"""Public coordinate interface; outputs geometry only, never robot commands."""

import numpy as np

from .board import distortion_vector
from .geometry import convert_target, invert_transform, pixel_to_camera, validate_transform


def target_coordinates(calibration, T_base_ee, *, pixel=None, depth=None,
                       depth_unit="m", point_cam=None, pose_cam=None, T_ee_tcp=None):
    """Convert one pixel+Z depth, camera point, or camera pose.

    T_base_ee must be a fresh measured pose supplied by the robot owner. This
    function does not synchronize sensors or authorize movement. All output
    translations are metres; T_ee_cam maps camera coordinates into current EE.
    Pixel coordinates must use the calibrated color image and aligned depth.
    Raw sensor depth units may be selected with depth_unit='raw'.
    A point gives position only; grasp orientation must be supplied separately.
    """
    if sum(value is not None for value in (pixel, point_cam, pose_cam)) != 1:
        raise ValueError("Provide exactly one of pixel, point_cam or pose_cam")
    if calibration.get("T_base_cam") is None:
        raise ValueError("No solved T_base_cam; calibration is pending")
    X = validate_transform(calibration["T_base_cam"])
    A = validate_transform(T_base_ee)
    if pixel is not None:
        if depth is None or depth_unit not in ("m", "raw"):
            raise ValueError("Pixel input needs depth and depth_unit m or raw")
        if len(pixel) != 2:
            raise ValueError("pixel must be [u,v]")
        if "resolution" in calibration:
            width, height = calibration["resolution"]
            if not (0 <= pixel[0] < width and 0 <= pixel[1] < height):
                raise ValueError("Pixel outside calibrated image")
        if depth_unit == "raw" and not 0 < depth < 65535:
            raise ValueError("Raw depth is missing, saturated or out of range")
        scale = calibration["depth_scale_m_per_raw_unit"] if depth_unit == "raw" else 1.0
        if not np.isfinite(scale) or scale <= 0:
            raise ValueError("Invalid depth scale")
        camera = calibration["camera"]
        point_cam = pixel_to_camera(*pixel, depth*scale, camera["intrinsics"], distortion_vector(camera["distortion"]))
    elif depth is not None:
        raise ValueError("Depth is only meaningful with pixel input")
    tcp = T_ee_tcp if T_ee_tcp is not None else calibration.get("T_ee_tcp")
    result = convert_target(X, A, point_cam=point_cam, pose_cam=pose_cam, T_ee_tcp=tcp)
    result["T_ee_cam"] = invert_transform(A) @ X
    result["units"] = "m_rad"
    result["physical_accuracy_verified"] = calibration.get("physical_accuracy_verified", False)
    return result
