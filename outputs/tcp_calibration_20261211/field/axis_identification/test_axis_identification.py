"""Independent synthetic fixtures: closed-form Rodrigues, no estimator helpers."""
import json
import unittest

import numpy as np

from axis_identification import (
    Limits, encoder_delta, estimate_axis, fit_fixed_axis,
    multi_axis_observability, validate_holdout,
)


def rotation(axis, angle):
    a = np.asarray(axis, dtype=float)
    a /= np.linalg.norm(a)
    x, y, z = a
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + np.sin(angle) * k + (1 - np.cos(angle)) * k @ k


AXIS = np.array([0.31, -0.72, 0.62])
AXIS /= np.linalg.norm(AXIS)
POINT = np.array([0.14, -0.09, 0.23])
POINT -= AXIS * (AXIS @ POINT)


def fixture(angle=0.20, axis=AXIS, point=POINT, seed=7,
            noise_r=0.0, noise_t=0.0, extra_translation=None):
    rng = np.random.default_rng(seed)
    before = np.eye(4)
    before[:3, :3] = rotation([0.4, 0.7, -0.2], 0.8 + seed * 0.013)
    before[:3, 3] = [0.13 + seed * 0.001, -0.08, 0.52]
    motion = np.eye(4)
    motion[:3, :3] = rotation(axis, angle)
    motion[:3, 3] = (np.eye(3) - motion[:3, :3]) @ point
    if extra_translation is not None:
        motion[:3, 3] += extra_translation
    after = motion @ before
    windows = []
    for pose in (before, after):
        frames = []
        for _ in range(8):
            frame = pose.copy()
            frame[:3, :3] = rotation(rng.normal(size=3), rng.normal() * noise_r) @ pose[:3, :3]
            frame[:3, 3] += rng.normal(size=3) * noise_t
            frames.append(frame)
        windows.append(np.array(frames))
    return dict(before=windows[0], after=windows[1], encoder_delta_rad=angle, source="synthetic")


class AxisTests(unittest.TestCase):
    def test_tick_delta_uses_actual_feedback(self):
        self.assertAlmostEqual(np.rad2deg(encoder_delta(2041, 2066)), 2.197265625)
        self.assertAlmostEqual(encoder_delta(2066, 2041), -encoder_delta(2041, 2066))

    def test_nontrivial_positive_negative_axis_and_encoder(self):
        for axis in (AXIS, -AXIS):
            for angle in (0.21, -0.17):
                with self.subTest(axis=axis, angle=angle):
                    result = estimate_axis(**fixture(angle=angle, axis=axis))
                    self.assertTrue(result["accepted"], result["rejection_reasons"])
                    np.testing.assert_allclose(result["axis_direction_cam"], axis, atol=1e-9)
                    np.testing.assert_allclose(result["closest_point_cam_m"], POINT, atol=1e-9)
                    self.assertAlmostEqual(result["visual_angle_rad"], angle, places=9)
                    self.assertAlmostEqual(result["screw_axial_residual_m"], 0, places=9)

    def test_space_transform_order(self):
        data = fixture()
        result = estimate_axis(**data)
        expected = data["after"][0] @ np.linalg.inv(data["before"][0])
        wrong = np.linalg.inv(data["before"][0]) @ data["after"][0]
        np.testing.assert_allclose(result["relative_transform"], expected, atol=1e-12)
        self.assertGreater(np.linalg.norm(expected - wrong), 0.05)

    def test_axis_origin_gauge_is_not_wrist_center(self):
        result = estimate_axis(**fixture(point=POINT + 1.3 * AXIS))
        np.testing.assert_allclose(result["closest_point_cam_m"], POINT, atol=1e-9)
        self.assertFalse(result["axis_origin_along_axis_identifiable"])
        self.assertIsNone(result["T_base_cam"])
        self.assertIsNone(result["T_Wr_TCP"])
        self.assertFalse(result["calibration_passed"])

    def test_noise_multi_frame(self):
        result = estimate_axis(**fixture(noise_r=0.00015, noise_t=0.00004))
        self.assertTrue(result["accepted"], result["rejection_reasons"])
        self.assertLess(np.linalg.norm(np.array(result["closest_point_cam_m"]) - POINT), 0.002)
        self.assertGreater(result["uncertainty"]["closest_point_sigma_max_m"], 0)

    def test_small_angle_amplification_and_rejection(self):
        large = estimate_axis(**fixture(angle=0.2))
        small = estimate_axis(**fixture(angle=0.003))
        self.assertFalse(small["accepted"])
        self.assertIn("small_rotation", small["rejection_reasons"])
        self.assertGreater(small["uncertainty"]["small_angle_amplification"],
                           large["uncertainty"]["small_angle_amplification"] * 50)
        self.assertGreater(small["uncertainty"]["closest_point_sigma_max_m"],
                           large["uncertainty"]["closest_point_sigma_max_m"] * 20)

    def test_zero_rotation_pure_translation_retains_diagnostics(self):
        result = estimate_axis(**fixture(angle=0, extra_translation=np.array([0.01, 0, 0])))
        self.assertFalse(result["accepted"])
        self.assertIsNone(result["axis_direction_cam"])
        self.assertGreater(result["translation_norm_m"], 0.009)
        json.dumps(result, allow_nan=False)

    def test_axial_translation_is_rejected(self):
        result = estimate_axis(**fixture(extra_translation=AXIS * 0.004))
        self.assertFalse(result["accepted"])
        self.assertIn("axial_translation_inconsistent", result["rejection_reasons"])
        self.assertAlmostEqual(result["screw_axial_residual_m"], 0.004, places=9)

    def test_encoder_angle_mismatch_rejected(self):
        data = fixture(angle=0.2)
        data["encoder_delta_rad"] = 0.1
        result = estimate_axis(**data)
        self.assertFalse(result["accepted"])
        self.assertIn("encoder_angle_mismatch", result["rejection_reasons"])

    def test_unstable_window_rejected_without_dropping_frames(self):
        data = fixture()
        data["after"][0, :3, 3] += [0.02, 0, 0]
        result = estimate_axis(**data)
        self.assertFalse(result["accepted"])
        self.assertIn("unstable_pose_window", result["rejection_reasons"])
        self.assertEqual(result["windows"]["after"]["frame_count"], 8)

    def test_multiaxis_coaxial_parallel_and_nonparallel(self):
        first = estimate_axis(**fixture())
        same = estimate_axis(**fixture(angle=-0.13, axis=-AXIS))
        parallel = estimate_axis(**fixture(point=POINT + np.array([0.1, 0.2, 0.3])))
        for second in (same, parallel):
            result = multi_axis_observability([first, second])
            self.assertFalse(result["accepted"])
            self.assertEqual(result["rank"], 2)
        other = estimate_axis(**fixture(axis=np.array([0.8, 0.6, 0.0])))
        result = multi_axis_observability([first, other])
        self.assertTrue(result["accepted"])
        self.assertEqual(result["rank"], 3)
        self.assertFalse(result["calibration_passed"])

    def test_fixed_axis_fit_and_independent_multi_pose_holdout(self):
        train = [fixture(angle=0.18, seed=11), fixture(angle=-0.14, seed=12)]
        model = fit_fixed_axis(train)
        self.assertTrue(model["accepted"], model["rejection_reasons"])
        np.testing.assert_allclose(model["closest_point_cam_m"], POINT, atol=1e-9)
        result = validate_holdout(model, [fixture(angle=0.12, seed=21), fixture(angle=-0.11, seed=22)])
        self.assertTrue(result["accepted"], result)
        for sample in result["motions"]:
            self.assertLess(sample["rotation_closure_deg"], 1e-5)
            self.assertLess(sample["translation_closure_m"], 1e-10)

    def test_transverse_slip_requires_multiple_motions(self):
        transverse = np.cross(AXIS, [0, 0, 1]) * 0.012
        bad = fixture(angle=0.16, seed=31, extra_translation=transverse)
        single = estimate_axis(**bad)
        self.assertTrue(single["accepted"], single["rejection_reasons"])
        model = fit_fixed_axis([fixture(angle=0.2, seed=32), fixture(angle=-0.18, seed=33)])
        held = validate_holdout(model, [bad])
        self.assertFalse(held["accepted"])
        self.assertIn("translation_closure_failed", held["motions"][0]["rejection_reasons"])
        fit_bad = fit_fixed_axis([fixture(angle=0.2, seed=34), bad])
        self.assertFalse(fit_bad["accepted"])

    def test_changed_axis_rejected_in_holdout(self):
        model = fit_fixed_axis([fixture(angle=0.2), fixture(angle=-0.17, seed=9)])
        result = validate_holdout(model, [fixture(axis=np.array([0.8, 0.6, 0.0]), seed=44)])
        self.assertFalse(result["accepted"])
        self.assertIn("axis_direction_inconsistent", result["motions"][0]["rejection_reasons"])

    def test_provenance_never_promotes_synthetic_or_unsynchronized(self):
        for source in ("synthetic", "historical_unsynchronized", "unspecified"):
            result = estimate_axis(**dict(fixture(), source=source), synchronized=True, rigid_mount_confirmed=True)
            self.assertFalse(result["eligible_measured_axis"])
            self.assertFalse(result["calibration_passed"])
        result = estimate_axis(**dict(fixture(), source="measured"), synchronized=False, rigid_mount_confirmed=True)
        self.assertFalse(result["eligible_measured_axis"])

    def test_invalid_transform_rejected(self):
        data = fixture()
        data["before"][0, 0, 0] = 2
        with self.assertRaises(ValueError):
            estimate_axis(**data)

    def test_noisy_fit_holdout_at_small_field_angle(self):
        train = [fixture(angle=0.033, seed=91, noise_r=0.0001, noise_t=0.00003),
                 fixture(angle=-0.031, seed=92, noise_r=0.0001, noise_t=0.00003)]
        model = fit_fixed_axis(train)
        self.assertTrue(model["accepted"], model["rejection_reasons"])
        held = validate_holdout(model, [fixture(angle=0.030, seed=93, noise_r=0.0001, noise_t=0.00003),
                                        fixture(angle=-0.029, seed=94, noise_r=0.0001, noise_t=0.00003)])
        self.assertTrue(held["accepted"], held)
        self.assertLess(np.linalg.norm(np.array(model["closest_point_cam_m"]) - POINT), 0.005)

    def test_nearly_parallel_excitation_is_rejected(self):
        near_axis = rotation([0.6, 0.2, 0.7], np.deg2rad(2)) @ AXIS
        result = multi_axis_observability([estimate_axis(**fixture()),
                                            estimate_axis(**fixture(axis=near_axis))])
        self.assertFalse(result["accepted"])
        self.assertLess(result["min_max_eigenvalue_ratio"], 0.02)

    def test_random_nontrivial_axes_and_reverse_rotations(self):
        rng = np.random.default_rng(12012)
        for index in range(20):
            axis = rng.normal(size=3)
            axis /= np.linalg.norm(axis)
            point = rng.uniform(-0.4, 0.4, size=3)
            expected = point - axis * (axis @ point)
            angle = rng.uniform(0.05, 0.5) * (-1 if index % 2 else 1)
            result = estimate_axis(**fixture(angle=angle, axis=axis, point=point, seed=index + 50))
            self.assertTrue(result["accepted"], result["rejection_reasons"])
            np.testing.assert_allclose(result["axis_direction_cam"], axis, atol=1e-9)
            np.testing.assert_allclose(result["closest_point_cam_m"], expected, atol=1e-9)

    def test_json_rejection_payloads_and_unusable_model(self):
        low = fixture(angle=0.001)
        model = fit_fixed_axis([low])
        self.assertFalse(model["accepted"])
        self.assertFalse(validate_holdout(model, [fixture()])["accepted"])
        self.assertFalse(validate_holdout(fit_fixed_axis([fixture(), fixture(angle=-0.16)]), [])["accepted"])
        for result in (estimate_axis(**low), model, multi_axis_observability([]),
                       fit_fixed_axis([]), validate_holdout(fit_fixed_axis([]), [fixture()])):
            json.dumps(result, allow_nan=False)

    def test_noise_floor_not_erased_by_identical_repeated_frames(self):
        data = fixture(angle=0.033)
        result = estimate_axis(**data)
        data["before"] = np.repeat(data["before"][:1], 80, axis=0)
        data["after"] = np.repeat(data["after"][:1], 80, axis=0)
        repeated = estimate_axis(**data)
        self.assertAlmostEqual(result["uncertainty"]["closest_point_sigma_max_m"],
                               repeated["uncertainty"]["closest_point_sigma_max_m"], places=8)

    def test_near_pi_and_zero_encoder_rejected(self):
        result = estimate_axis(**fixture(angle=np.pi - 0.001))
        self.assertFalse(result["accepted"])
        self.assertIn("near_pi_rotation", result["rejection_reasons"])
        data = fixture()
        data["encoder_delta_rad"] = 0
        result = estimate_axis(**data)
        self.assertFalse(result["accepted"])
        self.assertIn("zero_encoder_delta", result["rejection_reasons"])


if __name__ == "__main__":
    unittest.main(verbosity=2)
