"""Synthetic eye-to-hand tests with independent forward-model generation."""

import copy
import json
import unittest

import cv2
import numpy as np

from handeye.solver import solve_samples


def transform(rvec, translation):
    result = np.eye(4)
    result[:3, :3] = cv2.Rodrigues(np.asarray(rvec, dtype=float))[0]
    result[:3, 3] = translation
    return result


def synthetic(n=30, seed=17, noise=False):
    rng = np.random.default_rng(seed)
    X = transform([.45, -.65, 1.05], [.43, -.26, .81])
    Y = transform([-.35, .5, -.25], [.035, -.021, .115])
    samples = []
    for _ in range(n):
        A = transform(rng.uniform(-.9, .9, 3), rng.uniform(-.3, .3, 3))
        B = np.linalg.solve(X, A @ Y)
        if noise:
            # Independent measurement noise on robot and board, in radians/metres.
            A = A @ transform(rng.normal(0, .0006, 3), rng.normal(0, .00015, 3))
            B = B @ transform(rng.normal(0, .0012, 3), rng.normal(0, .0004, 3))
        samples.append({"T_base_ee": A, "T_cam_target": B,
                        "reprojection_error_px": .25})
    return samples, X, Y


def transform_error(actual, expected):
    actual = np.asarray(actual)
    translation = np.linalg.norm(actual[:3, 3] - expected[:3, 3]) * 1000
    angle = np.linalg.norm(cv2.Rodrigues(actual[:3, :3] @ expected[:3, :3].T)[0])
    return translation, np.degrees(angle)


class SolverTests(unittest.TestCase):
    def assert_transform_close(self, actual, expected, mm=.001, deg=.001):
        translation, angle = transform_error(actual, expected)
        self.assertLess(translation, mm)
        self.assertLess(angle, deg)

    def test_exact_nontrivial_double_transform_direction(self):
        samples, X, Y = synthetic(20)
        result = solve_samples(samples)
        self.assert_transform_close(result["T_base_cam"], X)
        self.assert_transform_close(result["T_ee_target"], Y)
        self.assertGreater(np.linalg.norm(np.asarray(result["T_base_cam"])-np.linalg.inv(X)), .5)
        self.assertEqual(result["inlier_indices"], list(range(20)))
        self.assertEqual(result["rejected_indices"], [])
        self.assertFalse(result["physical_verified"])
        json.dumps(result, allow_nan=False)
        for key in ("quaternion_base_cam_xyzw", "quaternion_ee_target_xyzw"):
            self.assertAlmostEqual(np.linalg.norm(result[key]), 1)
        self.assertLess(result["residuals"]["inliers"]["translation_mm"]["max"], .001)

    def test_opencv_inverse_input_required(self):
        samples, X, _ = synthetic(20)
        A = [s["T_base_ee"] for s in samples]
        B = [s["T_cam_target"] for s in samples]
        # Deliberately wrong standard eye-in-hand convention must NOT recover X.
        R, t = cv2.calibrateHandEye([a[:3, :3] for a in A], [a[:3, 3] for a in A],
                                    [b[:3, :3] for b in B], [b[:3, 3] for b in B],
                                    method=cv2.CALIB_HAND_EYE_PARK)
        wrong = np.eye(4)
        wrong[:3, :3], wrong[:3, 3] = R, t.reshape(3)
        self.assertGreater(np.linalg.norm(wrong-X), .1)

    def test_minimum_fifteen(self):
        samples, X, Y = synthetic(15)
        result = solve_samples(samples)
        self.assert_transform_close(result["T_base_cam"], X)
        self.assert_transform_close(result["T_ee_target"], Y)
        with self.assertRaisesRegex(ValueError, "15"):
            solve_samples(samples[:14])

    def test_noise(self):
        samples, X, Y = synthetic(35, noise=True)
        result = solve_samples(samples)
        self.assert_transform_close(result["T_base_cam"], X, mm=1.5, deg=.2)
        self.assert_transform_close(result["T_ee_target"], Y, mm=1.5, deg=.2)
        self.assertEqual(len(result["inlier_indices"]), 35)
        self.assertGreater(result["residuals"]["inliers"]["translation_mm"]["rms"], .1)

    def test_noise_and_outliers_with_misleading_reprojection(self):
        samples, X, Y = synthetic(40, noise=True)
        bad = [0, 3, 8, 11, 15, 21, 28, 35]
        for i in bad:
            samples[i]["T_cam_target"] = samples[i]["T_cam_target"] @ transform(
                [.25, -.18, .3], [.06, -.09, .13])
        samples[6]["reprojection_error_px"] = 9
        result = solve_samples(samples)
        self.assertEqual(result["rejected_indices"], sorted(bad + [6]))
        self.assert_transform_close(result["T_base_cam"], X, mm=1.5, deg=.2)
        self.assert_transform_close(result["T_ee_target"], Y, mm=1.5, deg=.2)
        self.assertEqual(result["sample_residuals"][6]["rejection_reason"], "reprojection_error")
        self.assertGreater(result["reprojection_error_px"]["all"]["max"], 8)
        self.assertLess(result["reprojection_error_px"]["inliers"]["max"], 1)

    def test_deterministic_and_inputs_unchanged(self):
        samples, _, _ = synthetic(18)
        original = copy.deepcopy(samples)
        first = solve_samples(samples, ransac_trials=8, random_seed=9)
        second = solve_samples(samples, ransac_trials=8, random_seed=9)
        self.assertEqual(first, second)
        for left, right in zip(samples, original):
            np.testing.assert_array_equal(left["T_base_ee"], right["T_base_ee"])
            np.testing.assert_array_equal(left["T_cam_target"], right["T_cam_target"])

    def test_coaxial_and_translation_only_degenerate(self):
        _, X, Y = synthetic()
        for mode in ("coaxial", "translation_only", "small_angle", "almost_coaxial"):
            samples = []
            for i in range(20):
                angle = (i-10) * .06
                rvec = {"coaxial": [0, 0, angle],
                        "translation_only": [0, 0, 0],
                        "small_angle": [.001*np.sin(i), .002*np.cos(i), .001*i],
                        "almost_coaxial": [.0001*np.sin(i), .0001*np.cos(i), angle]}[mode]
                A = transform(rvec, [.1*np.sin(i), .1*np.cos(i), .01*i])
                samples.append({"T_base_ee": A, "T_cam_target": np.linalg.solve(X, A@Y),
                                "reprojection_error_px": .2})
            with self.subTest(mode=mode), self.assertRaisesRegex(ValueError, "[Dd]egenerate"):
                solve_samples(samples)

    def test_outliers_cannot_supply_missing_axis_coverage(self):
        samples, X, Y = synthetic(30)
        for i in range(25):
            A = transform([0, 0, (i-12)*.04], [.01*i, .03, .1])
            samples[i]["T_base_ee"] = A
            samples[i]["T_cam_target"] = np.linalg.solve(X, A@Y)
        for i in range(25, 30):
            samples[i]["T_cam_target"] = transform([1., .4, -.7], [2., 1., -1.])
        with self.assertRaises(ValueError):
            solve_samples(samples)

    def test_not_enough_after_reprojection_filter(self):
        samples, _, _ = synthetic(20)
        for sample in samples[:6]:
            sample["reprojection_error_px"] = 5
        with self.assertRaisesRegex(ValueError, "15"):
            solve_samples(samples)

    def test_no_valid_consensus(self):
        samples, _, _ = synthetic(30)
        rng = np.random.default_rng(13)
        for sample in samples:
            sample["T_cam_target"] = transform(rng.normal(size=3), rng.normal(size=3))
        with self.assertRaisesRegex(ValueError, "consensus"):
            solve_samples(samples, ransac_trials=32)

    def test_invalid_samples_and_options(self):
        samples, _, _ = synthetic(16)
        for error in (float("nan"), -1., float("inf")):
            bad = copy.deepcopy(samples)
            bad[0]["reprojection_error_px"] = error
            with self.subTest(error=error), self.assertRaises(ValueError):
                solve_samples(bad)
        bad = copy.deepcopy(samples)
        del bad[0]["T_cam_target"]
        with self.assertRaises(ValueError):
            solve_samples(bad)
        bad = copy.deepcopy(samples)
        bad[0]["T_base_ee"][0, 0] = 3
        with self.assertRaises(ValueError):
            solve_samples(bad)
        for kwargs in ({"min_samples": 14}, {"translation_threshold_mm": -1},
                       {"rotation_threshold_deg": float("nan")},
                       {"ransac_trials": 0}, {"min_inlier_fraction": 1.1}):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                solve_samples(samples, **kwargs)


if __name__ == "__main__":
    unittest.main()
