"""Offline fixed-camera eye-to-hand calibration, A_i Y = X B_i.

A=T_base_ee, B=T_cam_target, X=T_base_cam, Y=T_ee_target.
Uses OpenCV PARK with inv(A) as gripper2base; its returned transform is X.
Robust consensus thresholds are application choices, not physical accuracy claims.
"""

from collections.abc import Mapping
from numbers import Integral, Real

import cv2
import numpy as np

from .geometry import (invert_transform, rotation_to_quaternion_xyzw,
                       validate_transform)


def _excitation(transforms, min_rotation_deg, min_axis_ratio):
    """Check all pairwise rotation vectors, so the first pose is not special."""
    vectors = []
    for i in range(len(transforms)):
        for j in range(i):
            rotation = transforms[i, :3, :3] @ transforms[j, :3, :3].T
            vectors.append(cv2.Rodrigues(rotation)[0].reshape(3))
    vectors = np.asarray(vectors)
    singular = np.linalg.svd(vectors, compute_uv=False)
    max_angle = float(np.degrees(np.max(np.linalg.norm(vectors, axis=1))))
    axis_ratio = float(singular[1] / singular[0]) if singular[0] > 1e-12 else 0.0
    secondary_rms = float(np.degrees(singular[1] / np.sqrt(len(vectors))))
    diagnostic = {"max_relative_rotation_deg": max_angle,
                  "second_to_first_axis_ratio": axis_ratio,
                  "secondary_rotation_rms_deg": secondary_rms}
    if max_angle < min_rotation_deg:
        raise ValueError(f"Degenerate small-angle motion: {max_angle:.3g} deg; "
                         f"need at least {min_rotation_deg:g} deg")
    if axis_ratio < min_axis_ratio or secondary_rms < min_rotation_deg * .2:
        raise ValueError("Degenerate coaxial/near-coaxial motion: insufficient "
                         "rotation about a second independent axis")
    return diagnostic


def _mean_transform(transforms):
    result = np.eye(4)
    U, _, Vt = np.linalg.svd(np.mean(transforms[:, :3, :3], axis=0))
    result[:3, :3] = U @ np.diag([1., 1., np.linalg.det(U @ Vt)]) @ Vt
    result[:3, 3] = np.mean(transforms[:, :3, 3], axis=0)
    return result


def _fit(inverse_A, B, indices):
    a, b = inverse_A[indices], B[indices]
    R, t = cv2.calibrateHandEye(
        [item[:3, :3] for item in a], [item[:3, 3] for item in a],
        [item[:3, :3] for item in b], [item[:3, 3] for item in b],
        method=cv2.CALIB_HAND_EYE_PARK,
    )
    X = np.eye(4)
    X[:3, :3], X[:3, 3] = R, np.asarray(t).reshape(3)
    X = validate_transform(X)
    Y = validate_transform(_mean_transform(a @ X @ b))
    return X, Y


def _residuals(A, B, X, Y):
    left, right = A @ Y, X @ B
    translation_mm = np.linalg.norm(left[:, :3, 3] - right[:, :3, 3], axis=1) * 1000
    delta_R = left[:, :3, :3] @ np.transpose(right[:, :3, :3], (0, 2, 1))
    cosine = (np.trace(delta_R, axis1=1, axis2=2) - 1) / 2
    rotation_deg = np.degrees(np.arccos(np.clip(cosine, -1, 1)))
    return translation_mm, rotation_deg


def _summary(values):
    values = np.asarray(values, dtype=float)
    return {"count": int(values.size), "mean": float(np.mean(values)),
            "median": float(np.median(values)),
            "rms": float(np.sqrt(np.mean(values**2))),
            "p95": float(np.percentile(values, 95)), "max": float(np.max(values))}


def solve_samples(samples, *, min_samples=15, max_reprojection_error_px=3.0,
                  translation_threshold_mm=5.0, rotation_threshold_deg=1.0,
                  min_rotation_deg=10.0, min_axis_ratio=0.1,
                  min_inlier_fraction=0.6, ransac_trials=128, random_seed=0):
    """Estimate fixed X/Y from >=15 paired transforms in metres.

    Each sample is a mapping containing T_base_ee (4x4), T_cam_target (4x4),
    reprojection_error_px (finite nonnegative scalar). Input data is not mutated.
    Invalid samples raise ValueError; high reprojection errors are excluded.
    RANSAC uses six-pose subsets and joint translation/rotation closure gates.
    At least max(min_samples, ceil(min_inlier_fraction * total_count)) inliers
    must remain, and final inliers must pass the same excitation checks.

    Returns a JSON-serializable dict with T_base_cam (X), T_ee_target (Y),
    quaternion_base_cam_xyzw, quaternion_ee_target_xyzw, inlier_indices,
    rejected_indices, sample_residuals, residuals, reprojection_error_px,
    excitation, thresholds, method, convention, sample_count, physical_verified,
    and status. Residual summaries distinguish all samples and final inliers;
    each summary has count/mean/median/rms/p95/max. No real-world verification
    is implied. Degenerate/inconsistent data raises ValueError, never a matrix.
    """
    if isinstance(min_samples, bool) or not isinstance(min_samples, Integral) or min_samples < 15:
        raise ValueError("min_samples must be an integer >=15")
    if isinstance(ransac_trials, bool) or not isinstance(ransac_trials, Integral) or ransac_trials < 1:
        raise ValueError("ransac_trials must be a positive integer")
    if isinstance(random_seed, bool) or not isinstance(random_seed, Integral) or random_seed < 0:
        raise ValueError("random_seed must be a nonnegative integer")
    options = {"max_reprojection_error_px": max_reprojection_error_px,
               "translation_threshold_mm": translation_threshold_mm,
               "rotation_threshold_deg": rotation_threshold_deg,
               "min_rotation_deg": min_rotation_deg, "min_axis_ratio": min_axis_ratio,
               "min_inlier_fraction": min_inlier_fraction}
    for name, value in options.items():
        if isinstance(value, bool) or not isinstance(value, Real) or not np.isfinite(value) or value <= 0:
            raise ValueError(f"{name} must be finite and positive")
    if min_axis_ratio > 1 or min_inlier_fraction > 1:
        raise ValueError("min_axis_ratio and min_inlier_fraction must be <=1")
    if min_rotation_deg > 180 or rotation_threshold_deg > 180:
        raise ValueError("rotation thresholds must not exceed 180 degrees")
    try:
        samples = list(samples)
    except TypeError as exc:
        raise ValueError("samples must be an iterable of sample mappings") from exc
    n = len(samples)
    if n < min_samples:
        raise ValueError(f"Need at least {min_samples} paired poses; received {n}")
    a_values, b_values, reprojection = [], [], []
    for i, sample in enumerate(samples):
        if not isinstance(sample, Mapping):
            raise ValueError(f"sample {i} must be a mapping")
        try:
            a_values.append(validate_transform(sample["T_base_ee"]))
            b_values.append(validate_transform(sample["T_cam_target"]))
            error = sample["reprojection_error_px"]
            if isinstance(error, bool) or not isinstance(error, Real) or not np.isfinite(error) or error < 0:
                raise ValueError("reprojection_error_px must be finite and nonnegative")
            reprojection.append(float(error))
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError(f"Invalid sample {i}: {exc}") from exc
    A, B = np.asarray(a_values), np.asarray(b_values)
    inverse_A = np.asarray([invert_transform(a) for a in A])
    reprojection = np.asarray(reprojection)
    eligible = reprojection <= max_reprojection_error_px
    eligible_indices = np.flatnonzero(eligible)
    required = max(min_samples, int(np.ceil(min_inlier_fraction * n)))
    if len(eligible_indices) < required:
        raise ValueError(f"Need at least {required} inliers (minimum {min_samples}); "
                         "too few after reprojection filtering")
    before = _excitation(A[eligible], min_rotation_deg, min_axis_ratio)
    _excitation(B[eligible], min_rotation_deg, min_axis_ratio)
    rng = np.random.default_rng(random_seed)
    best_mask, best_score = None, (-1, -np.inf)
    for trial in range(ransac_trials + 1):
        indices = (eligible_indices if trial == 0
                   else rng.choice(eligible_indices, size=6, replace=False))
        try:
            _excitation(A[indices], min_rotation_deg, min_axis_ratio)
            _excitation(B[indices], min_rotation_deg, min_axis_ratio)
            X, Y = _fit(inverse_A, B, indices)
        except (ValueError, cv2.error, np.linalg.LinAlgError):
            continue
        t_error, r_error = _residuals(A, B, X, Y)
        mask = (eligible & (t_error <= translation_threshold_mm)
                & (r_error <= rotation_threshold_deg))
        count = int(np.sum(mask))
        if count < required:
            continue
        # A few bad poses must not create apparent observability for an otherwise
        # coaxial consensus. Check both robot and camera rotation coverage.
        try:
            _excitation(A[mask], min_rotation_deg, min_axis_ratio)
            _excitation(B[mask], min_rotation_deg, min_axis_ratio)
        except ValueError:
            continue
        cost = float(np.median(t_error[mask] / translation_threshold_mm
                               + r_error[mask] / rotation_threshold_deg))
        score = (count, -cost)
        if score > best_score:
            best_mask, best_score = mask, score
        if count == len(eligible_indices):
            break
    if best_mask is None:
        raise ValueError("No nondegenerate consensus with enough inliers; "
                         "check pose direction, units, synchronization and motion coverage")
    mask = best_mask
    for _ in range(15):
        _excitation(A[mask], min_rotation_deg, min_axis_ratio)
        _excitation(B[mask], min_rotation_deg, min_axis_ratio)
        try:
            X, Y = _fit(inverse_A, B, np.flatnonzero(mask))
        except (ValueError, cv2.error, np.linalg.LinAlgError) as exc:
            raise ValueError("Final consensus fit failed") from exc
        t_error, r_error = _residuals(A, B, X, Y)
        updated = (eligible & (t_error <= translation_threshold_mm)
                   & (r_error <= rotation_threshold_deg))
        if int(np.sum(updated)) < required:
            raise ValueError("Refitted consensus has too few inliers")
        if np.array_equal(updated, mask):
            break
        mask = updated
    else:
        raise ValueError("Robust consensus did not stabilize")
    final_robot = _excitation(A[mask], min_rotation_deg, min_axis_ratio)
    final_camera = _excitation(B[mask], min_rotation_deg, min_axis_ratio)
    residual_summaries, reprojection_summaries = {}, {}
    for name, select in (("all", np.ones(n, dtype=bool)), ("inliers", mask)):
        residual_summaries[name] = {"translation_mm": _summary(t_error[select]),
                                    "rotation_deg": _summary(r_error[select])}
        reprojection_summaries[name] = _summary(reprojection[select])
    rows = []
    for i in range(n):
        reason = None if mask[i] else (
            "reprojection_error" if not eligible[i] else "closure_residual")
        rows.append({"index": i, "inlier": bool(mask[i]),
                     "translation_mm": float(t_error[i]), "rotation_deg": float(r_error[i]),
                     "reprojection_error_px": float(reprojection[i]), "rejection_reason": reason})
    return {
        "T_base_cam": X.tolist(), "T_ee_target": Y.tolist(),
        "quaternion_base_cam_xyzw": rotation_to_quaternion_xyzw(X[:3, :3]).tolist(),
        "quaternion_ee_target_xyzw": rotation_to_quaternion_xyzw(Y[:3, :3]).tolist(),
        "inlier_indices": np.flatnonzero(mask).tolist(),
        "rejected_indices": np.flatnonzero(~mask).tolist(),
        "sample_count": n, "sample_residuals": rows, "residuals": residual_summaries,
        "reprojection_error_px": reprojection_summaries,
        "excitation": {"eligible_robot": before, "inlier_robot": final_robot,
                       "inlier_camera": final_camera},
        "thresholds": {**{key: float(value) for key, value in options.items()},
                       "min_samples": int(min_samples), "required_inliers": required,
                       "ransac_trials": int(ransac_trials), "random_seed": int(random_seed)},
        "method": "OpenCV PARK with inv(T_base_ee), six-pose RANSAC and inlier refit",
        "convention": "A_i Y = X B_i; X=T_base_cam; Y=T_ee_target; metres; quaternion xyzw",
        "physical_verified": False, "status": "offline_unverified",
    }
