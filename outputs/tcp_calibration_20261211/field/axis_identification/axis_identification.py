"""Offline spatial revolute-axis estimation; translations in metres, angles in radians.

No device access, FK assumptions, hand-eye solver, or physical wrist-origin inference.
See INTERFACE.md for provenance requirements and unobservable quantities.
"""
from dataclasses import asdict, dataclass

import cv2
import numpy as np


@dataclass(frozen=True)
class Limits:
    min_angle_deg: float = 0.5
    near_pi_margin_deg: float = 0.5
    max_encoder_error_deg: float = 0.5
    rotation_noise_floor_deg: float = 0.02
    translation_noise_floor_m: float = 0.00005
    max_axis_sigma_deg: float = 5.0
    max_point_sigma_m: float = 0.010
    max_axial_residual_m: float = 0.001
    max_window_rotation_deg: float = 0.3
    max_window_translation_m: float = 0.002
    max_axis_consistency_deg: float = 3.0
    max_axis_line_offset_m: float = 0.010
    max_rotation_closure_deg: float = 0.5
    max_translation_closure_m: float = 0.002

    def __post_init__(self):
        if any(not np.isfinite(v) or v <= 0 for v in asdict(self).values()):
            raise ValueError("Limits must be finite and positive")
        if self.min_angle_deg + self.near_pi_margin_deg >= 180:
            raise ValueError("Angular limits leave no usable rotation interval")


def encoder_delta(before_tick, after_tick, ticks_per_revolution=4096):
    """Convert unwrapped actual feedback differences, never commanded targets."""
    values = np.asarray([before_tick, after_tick, ticks_per_revolution], dtype=float)
    if not np.all(np.isfinite(values)) or ticks_per_revolution <= 0:
        raise ValueError("Finite ticks and a positive revolution scale are required")
    return float((after_tick - before_tick) * (2 * np.pi / ticks_per_revolution))


def _rotvec(rotation):
    # OpenCV's inverse Rodrigues rounds extremely small rotations to zero.
    vee = np.array([rotation[2, 1] - rotation[1, 2],
                    rotation[0, 2] - rotation[2, 0],
                    rotation[1, 0] - rotation[0, 1]]) / 2
    angle = np.arctan2(np.linalg.norm(vee), (np.trace(rotation) - 1) / 2)
    if angle < 1e-4:
        return vee if angle < 1e-12 else vee * angle / np.sin(angle)
    return cv2.Rodrigues(rotation)[0].ravel()


def _relative(before, after):
    result = np.eye(4)
    result[:3, :3] = after[:3, :3] @ before[:3, :3].T
    result[:3, 3] = after[:3, 3] - result[:3, :3] @ before[:3, 3]
    return result


def _window(poses, limits):
    frames = np.asarray(poses, dtype=float)
    if frames.ndim != 3 or frames.shape[1:] != (4, 4) or len(frames) < 2:
        raise ValueError("Each static window requires at least two 4x4 poses")
    if not np.all(np.isfinite(frames)):
        raise ValueError("Pose matrices must be finite")
    if not np.allclose(frames[:, 3], [0, 0, 0, 1], atol=1e-8, rtol=0):
        raise ValueError("Invalid homogeneous bottom row")
    rotations = frames[:, :3, :3]
    if (not np.allclose(rotations @ rotations.transpose(0, 2, 1), np.eye(3), atol=1e-6, rtol=0)
            or not np.allclose(np.linalg.det(rotations), 1, atol=1e-6, rtol=0)):
        raise ValueError("Rotation matrices must belong to SO(3)")
    u, _, vt = np.linalg.svd(rotations.mean(axis=0))
    mean = np.eye(4)
    mean[:3, :3] = u @ np.diag([1, 1, np.linalg.det(u @ vt)]) @ vt
    mean[:3, 3] = frames[:, :3, 3].mean(axis=0)
    dr = np.array([_rotvec(r @ mean[:3, :3].T) for r in rotations])
    dt = frames[:, :3, 3] - mean[:3, 3]
    # Maximum sample-covariance eigenvalue gives a conservative isotropic proxy.
    sigma_r = max(np.deg2rad(limits.rotation_noise_floor_deg),
                  np.sqrt(max(0, np.linalg.eigvalsh(np.cov(dr.T)).max()) / len(frames)))
    sigma_t = max(limits.translation_noise_floor_m,
                  np.sqrt(max(0, np.linalg.eigvalsh(np.cov(dt.T)).max()) / len(frames)))
    diagnostics = {
        "frame_count": len(frames), "mean_pose": mean.tolist(),
        "max_rotation_deviation_deg": float(np.rad2deg(np.linalg.norm(dr, axis=1).max())),
        "max_translation_deviation_m": float(np.linalg.norm(dt, axis=1).max()),
        "mean_rotation_sigma_rad": float(sigma_r), "mean_translation_sigma_m": float(sigma_t),
    }
    return mean, diagnostics


def _geometry(before, after, sign):
    delta = _relative(before, after)
    vector = _rotvec(delta[:3, :3])
    magnitude = np.linalg.norm(vector)
    if magnitude < 1e-9:
        return delta, magnitude, None, None, None
    axis = vector / magnitude * sign
    axial = float(axis @ delta[:3, 3])
    matrix = np.vstack((np.eye(3) - delta[:3, :3], axis))
    rhs = np.r_[delta[:3, 3] - axial * axis, 0.0]
    point = np.linalg.lstsq(matrix, rhs, rcond=None)[0]
    return delta, magnitude, axis, point, axial


def _uncertainty(before, after, sign, windows, angle):
    # Differentiate two mean poses (camera-frame rotation, independent translation).
    # This retains the rotation-induced coupling in t_after - R_rel @ t_before.
    jacobian = np.empty((7, 12))
    steps = [1e-6] * 3 + [1e-6] * 3
    sigmas = []
    for window in windows:
        sigmas.extend([window["mean_rotation_sigma_rad"]] * 3)
        sigmas.extend([window["mean_translation_sigma_m"]] * 3)
    for index in range(12):
        local = index % 6
        step = steps[local]
        values = []
        for polarity in (-1, 1):
            pair = [before.copy(), after.copy()]
            pose = pair[index // 6]
            if local < 3:
                perturbation = np.eye(3)[local] * step * polarity
                pose[:3, :3] = cv2.Rodrigues(perturbation)[0] @ pose[:3, :3]
            else:
                pose[local - 3, 3] += step * polarity
            _, _, axis, point, axial = _geometry(*pair, sign)
            if axis is None:
                return {"available": False, "reason": "linearization_at_zero_rotation"}
            values.append(np.r_[axis, point, axial])
        jacobian[:, index] = (values[1] - values[0]) / (2 * step)
    scaled = jacobian * np.asarray(sigmas)
    covariance = scaled @ scaled.T
    sigma_a = np.sqrt(max(0, np.linalg.eigvalsh(covariance[:3, :3]).max()))
    sigma_c = np.sqrt(max(0, np.linalg.eigvalsh(covariance[3:6, 3:6]).max()))
    gain = 2 * np.sin(angle / 2)
    return {
        "available": True, "method": "first_order_independent_pose_means_with_noise_floors",
        "is_calibrated_confidence_interval": False,
        "axis_direction_sigma_deg": float(np.rad2deg(sigma_a)),
        "closest_point_sigma_max_m": float(sigma_c),
        "closest_point_covariance_m2": covariance[3:6, 3:6].tolist(),
        "screw_axial_sigma_m": float(np.sqrt(max(0, covariance[6, 6]))),
        "small_angle_amplification": float(1 / gain),
        "observable_singular_values": [float(gain), float(gain)],
        "observable_condition_number": 1.0,
        "full_condition_number": None, "full_condition_number_is_infinite": True,
        "point_constraint_rank": 2, "unobservable_dimensions": 1,
    }


def _boundaries():
    return {"calibration_passed": False, "T_base_cam": None, "T_Wr_TCP": None,
            "axis_origin_along_axis_identifiable": False,
            "closest_point_is_wrist_center": False}


def estimate_axis(before, after, encoder_delta_rad, *, limits=Limits(),
                  source="unspecified", synchronized=False, rigid_mount_confirmed=False):
    """Estimate one spatial axis from two static multi-frame pose windows.

    accepted means numerical axis-quality only. Provenance flags do not certify evidence.
    A rejected result retains all computable geometry and diagnostics.
    """
    if not np.isscalar(encoder_delta_rad) or not np.isfinite(encoder_delta_rad):
        raise ValueError("Actual encoder delta must be a finite scalar in radians")
    b, bw = _window(before, limits)
    f, fw = _window(after, limits)
    sign = -1.0 if encoder_delta_rad < 0 else 1.0
    delta, angle, axis, point, axial = _geometry(b, f, sign)
    reasons = []
    warnings = ["axis_along_line_origin_unobservable", "single_pair_transverse_slip_unobservable"]
    if not synchronized:
        warnings.append("camera_encoder_windows_not_verified_synchronized")
    if not rigid_mount_confirmed:
        warnings.append("rigid_board_mount_not_verified")
    if source != "measured":
        warnings.append("not_verified_measured_source")
    if any(w["max_rotation_deviation_deg"] > limits.max_window_rotation_deg or
           w["max_translation_deviation_m"] > limits.max_window_translation_m for w in (bw, fw)):
        reasons.append("unstable_pose_window")
    if abs(encoder_delta_rad) < 1e-9:
        reasons.append("zero_encoder_delta")
    if abs(encoder_delta_rad) >= np.pi:
        reasons.append("encoder_delta_outside_principal_rotation_interval")
    if np.rad2deg(angle) < limits.min_angle_deg:
        reasons.append("small_rotation")
    if np.rad2deg(angle) > 180 - limits.near_pi_margin_deg:
        reasons.append("near_pi_rotation")
    encoder_error = abs(angle - abs(encoder_delta_rad))
    if np.rad2deg(encoder_error) > limits.max_encoder_error_deg:
        reasons.append("encoder_angle_mismatch")
    uncertainty = {"available": False, "reason": "rotation_axis_undefined",
                   "point_constraint_rank": 0, "unobservable_dimensions": 3}
    if axis is not None:
        uncertainty = _uncertainty(b, f, sign, (bw, fw), angle)
        if abs(axial) > limits.max_axial_residual_m:
            reasons.append("axial_translation_inconsistent")
        if uncertainty["available"]:
            if uncertainty["axis_direction_sigma_deg"] > limits.max_axis_sigma_deg:
                reasons.append("axis_direction_uncertain")
            if uncertainty["closest_point_sigma_max_m"] > limits.max_point_sigma_m:
                reasons.append("axis_position_uncertain")
        else:
            reasons.append("uncertainty_unavailable")
    else:
        reasons.append("rotation_axis_undefined")
    accepted = not reasons
    return {
        **_boundaries(), "accepted": accepted, "rejection_reasons": reasons, "warnings": warnings,
        "eligible_measured_axis": bool(accepted and source == "measured" and synchronized and rigid_mount_confirmed),
        "provenance": {"source": source, "synchronized": bool(synchronized),
                       "rigid_mount_confirmed": bool(rigid_mount_confirmed)},
        "axis_direction_cam": None if axis is None else axis.tolist(),
        "axis_sign_convention": "positive_actual_encoder_delta",
        "axis_sign_identifiable": bool(axis is not None and abs(encoder_delta_rad) >= 1e-9),
        "closest_point_cam_m": None if point is None else point.tolist(),
        "visual_angle_rad": float(sign * angle), "visual_angle_deg": float(np.rad2deg(sign * angle)),
        "encoder_delta_rad": float(encoder_delta_rad), "encoder_delta_deg": float(np.rad2deg(encoder_delta_rad)),
        "encoder_angle_error_deg": float(np.rad2deg(encoder_error)),
        "screw_axial_residual_m": axial,
        "screw_pitch_m_per_rad": None if axis is None else float(axial / (sign * angle)),
        "relative_transform": delta.tolist(), "translation_norm_m": float(np.linalg.norm(delta[:3, 3])),
        "windows": {"before": bw, "after": fw}, "uncertainty": uncertainty, "limits": asdict(limits),
    }


def _motion_transform(axis, point, angle):
    result = np.eye(4)
    result[:3, :3] = cv2.Rodrigues(np.asarray(axis) * angle)[0]
    result[:3, 3] = (np.eye(3) - result[:3, :3]) @ point
    return result


def _closure(model, observed, limits):
    reasons = [] if observed["accepted"] else ["motion_quality_rejected"]
    axis = np.asarray(model["axis_direction_cam"])
    point = np.asarray(model["closest_point_cam_m"])
    before = np.asarray(observed["windows"]["before"]["mean_pose"])
    after = np.asarray(observed["windows"]["after"]["mean_pose"])
    prediction = _motion_transform(axis, point, observed["encoder_delta_rad"]) @ before
    rotation_error = float(np.rad2deg(np.linalg.norm(_rotvec(prediction[:3, :3] @ after[:3, :3].T))))
    translation_error = float(np.linalg.norm(prediction[:3, 3] - after[:3, 3]))
    direction_error = line_offset = None
    if observed["axis_direction_cam"] is not None:
        direction_error = float(np.rad2deg(np.arccos(np.clip(axis @ observed["axis_direction_cam"], -1, 1))))
        line_offset = float(np.linalg.norm((np.eye(3) - np.outer(axis, axis)) @
                                          (np.asarray(observed["closest_point_cam_m"]) - point)))
        if direction_error > limits.max_axis_consistency_deg:
            reasons.append("axis_direction_inconsistent")
        if line_offset > limits.max_axis_line_offset_m:
            reasons.append("axis_line_inconsistent")
    if rotation_error > limits.max_rotation_closure_deg:
        reasons.append("rotation_closure_failed")
    if translation_error > limits.max_translation_closure_m:
        reasons.append("translation_closure_failed")
    return {"accepted": not reasons, "rejection_reasons": reasons,
            "rotation_closure_deg": rotation_error, "translation_closure_m": translation_error,
            "axis_direction_difference_deg": direction_error, "axis_line_offset_m": line_offset,
            "predicted_after_pose": prediction.tolist(), "observed": observed}


def fit_fixed_axis(training_motions, *, limits=Limits()):
    """Fit one spatially fixed axis; angles are actual encoder differences.

    Per-motion numerical quality and consistency are mandatory. This cannot fix
    upstream-joint movement, unobserved mounting slip, or missing provenance.
    """
    observed = [estimate_axis(**motion, limits=limits) for motion in training_motions]
    model = {**_boundaries(), "accepted": False, "eligible_measured_axis": False,
             "rejection_reasons": [], "axis_direction_cam": None, "closest_point_cam_m": None,
             "training_motion_count": len(observed), "training_diagnostics": observed,
             "training_closure": [], "limits": asdict(limits)}
    if len(observed) < 2:
        model["rejection_reasons"].append("insufficient_training_motions")
    if any(not item["accepted"] for item in observed):
        model["rejection_reasons"].append("training_motion_quality_rejected")
    usable = [item for item in observed if item["axis_direction_cam"] is not None]
    if not usable:
        model["rejection_reasons"].append("no_defined_axis")
        return model
    weights = np.array([item["encoder_delta_rad"] ** 2 for item in usable])
    summed = weights @ np.array([item["axis_direction_cam"] for item in usable])
    if np.linalg.norm(summed) < 1e-12:
        model["rejection_reasons"].append("inconsistent_or_zero_axis_excitation")
        return model
    axis = summed / np.linalg.norm(summed)
    _, _, vt = np.linalg.svd(axis.reshape(1, 3), full_matrices=True)
    basis = vt[1:].T
    matrices, offsets = [], []
    for item in usable:
        rotation = cv2.Rodrigues(axis * item["encoder_delta_rad"])[0]
        matrices.append((np.eye(3) - rotation) @ basis)
        offsets.append(np.asarray(item["relative_transform"])[:3, 3])
    point = basis @ np.linalg.lstsq(np.vstack(matrices), np.concatenate(offsets), rcond=None)[0]
    model["axis_direction_cam"] = axis.tolist()
    model["closest_point_cam_m"] = point.tolist()
    model["training_closure"] = [_closure(model, item, limits) for item in observed]
    if any(not check["accepted"] for check in model["training_closure"]):
        model["rejection_reasons"].append("fixed_axis_training_inconsistent")
    model["accepted"] = not model["rejection_reasons"]
    model["eligible_measured_axis"] = bool(model["accepted"] and all(item["eligible_measured_axis"] for item in observed))
    return model


def validate_holdout(model, held_out_motions, *, limits=Limits()):
    """Evaluate frozen model; caller must keep holdout windows disjoint from training."""
    observed = [estimate_axis(**motion, limits=limits) for motion in held_out_motions]
    reasons = []
    if not model["accepted"]:
        reasons.append("training_model_rejected")
    if not observed:
        reasons.append("no_holdout_motions")
    if model["axis_direction_cam"] is None:
        checks = [{"accepted": False, "rejection_reasons": ["undefined_model_axis"], "observed": item}
                  for item in observed]
        reasons.append("undefined_model_axis")
    else:
        checks = [_closure(model, item, limits) for item in observed]
    if any(not item["accepted"] for item in checks):
        reasons.append("holdout_inconsistent")
    return {**_boundaries(), "accepted": not reasons, "rejection_reasons": reasons,
            "model_refitted": False, "split_independence": "caller_must_ensure_disjoint_windows",
            "holdout_motion_count": len(checks), "motions": checks, "limits": asdict(limits)}


def multi_axis_observability(axis_results, *, min_eigenvalue_ratio=0.02):
    """Necessary directional excitation only; parallel axes remain rank deficient."""
    if not 0 < min_eigenvalue_ratio <= 1:
        raise ValueError("Eigenvalue ratio threshold must be in (0, 1]")
    items = list(axis_results)
    valid = [item for item in items if item["accepted"] and item["axis_direction_cam"] is not None]
    information = np.zeros((3, 3))
    axes = [np.asarray(item["axis_direction_cam"]) for item in valid]
    for axis in axes:
        information += np.eye(3) - np.outer(axis, axis)
    eigenvalues = np.maximum(0, np.linalg.eigvalsh(information))
    ratio = float(eigenvalues[0] / eigenvalues[-1]) if eigenvalues[-1] > 0 else 0.0
    rank = int(np.sum(eigenvalues > max(1e-10, eigenvalues[-1] * 1e-8)))
    separations = [float(np.rad2deg(np.arccos(np.clip(abs(a @ b), 0, 1))))
                   for i, a in enumerate(axes) for b in axes[i + 1:]]
    reasons = []
    if len(valid) != len(items):
        reasons.append("input_axis_quality_rejected")
    if len(valid) < 2:
        reasons.append("insufficient_axes")
    if ratio < min_eigenvalue_ratio:
        reasons.append("parallel_or_insufficient_independent_axis_excitation")
    return {**_boundaries(), "accepted": not reasons, "rejection_reasons": reasons,
            "input_axis_count": len(items), "usable_axis_count": len(valid),
            "rank": rank, "direction_information_matrix": information.tolist(),
            "eigenvalues": eigenvalues.tolist(), "min_max_eigenvalue_ratio": ratio,
            "required_min_eigenvalue_ratio": min_eigenvalue_ratio,
            "max_unoriented_axis_separation_deg": max(separations, default=0.0),
            "sufficient_for_full_calibration": False}
